'''
Fly ArduPlane QuadPlane in SITL

AP_FLAKE8_CLEAN

'''

import collections
import math
import operator
import os
import tempfile

import numpy

from pymavlink import mavutil
from pymavlink import quaternion
from pymavlink.mavftp import MAVFTP as MavFTP
from pymavlink.rotmat import Vector3

import vehicle_test_suite

from vehicle_test_suite import EKF_MAG_OFFSETS_SAVED
from vehicle_test_suite import AltFrame
from vehicle_test_suite import AutoTestTimeoutException
from vehicle_test_suite import Location
from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import PreconditionFailedException
from vehicle_test_suite import Test

# get location of scripts
testdir = os.path.dirname(os.path.realpath(__file__))
WIND = "0,180,0.2"  # speed,direction,variance
SITL_START_LOCATION = Location(-27.274439, 151.290064, 343, AltFrame.ABSOLUTE)
SITL_START_HEADING = 8.7


class AutoTestQuadPlane(vehicle_test_suite.TestSuite):

    @staticmethod
    def get_not_armable_mode_list():
        return []

    @staticmethod
    def get_not_disarmed_settable_modes_list():
        return []

    @staticmethod
    def get_no_position_not_settable_modes_list():
        return []

    @staticmethod
    def get_position_armable_modes_list():
        return []

    @staticmethod
    def get_normal_armable_modes_list():
        return []

    def vehicleinfo_key(self):
        return 'ArduPlane'

    def default_frame(self):
        return "quadplane"

    def test_filepath(self):
        return os.path.realpath(__file__)

    def sitl_start_location(self):
        return SITL_START_LOCATION

    def sitl_start_heading(self):
        return SITL_START_HEADING

    def log_name(self):
        return "QuadPlane"

    def set_current_test_name(self, name):
        self.current_test_name_directory = "ArduPlane_Tests/" + name + "/"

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

    def AirMode(self):
        """Check that plane.air_mode turns on and off as required"""
        self.progress("########## Testing AirMode operation")
        self.set_parameter("AHRS_EKF_TYPE", 10)
        self.change_mode('QSTABILIZE')
        self.wait_ready_to_arm()

        """
        SPIN_ARM and SPIN_MIN default to 0.10 and 0.15
        when armed with zero throttle in AirMode, motor PWM should be at SPIN_MIN
        If AirMode is off, motor PWM will drop to SPIN_ARM
        """

        self.progress("Verify that SERVO5 is Motor1 (default)")
        motor1_servo_function_lp = 33
        if (self.get_parameter('SERVO5_FUNCTION') != motor1_servo_function_lp):
            raise PreconditionFailedException("SERVO5_FUNCTION not %d" % motor1_servo_function_lp)

        self.progress("Verify that flightmode channel is 5 (default)")
        default_fltmode_ch = 5
        if (self.get_parameter("FLTMODE_CH") != default_fltmode_ch):
            raise PreconditionFailedException("FLTMODE_CH not %d" % default_fltmode_ch)

        """When disarmed, motor PWM will drop to min_pwm"""
        min_pwm = self.get_parameter("Q_M_PWM_MIN")

        self.progress("Verify Motor1 is at min_pwm when disarmed")
        self.wait_servo_channel_value(5, min_pwm, comparator=operator.eq)

        armdisarm_option = 154
        arm_ch = 8
        self.set_parameter("RC%d_OPTION" % arm_ch, armdisarm_option)
        self.progress("Configured RC%d as ARMDISARM switch" % arm_ch)

        """arm with GCS, record Motor1 SPIN_ARM PWM output and disarm"""
        spool_delay = self.get_parameter("Q_M_SPOOL_TIME") + 0.25
        self.zero_throttle()
        self.arm_vehicle()
        self.progress("Waiting for Motor1 to spool up to SPIN_ARM")
        self.delay_sim_time(spool_delay, reason="motor spool-up")
        spin_arm_pwm = self.wait_servo_channel_value(5, min_pwm, comparator=operator.gt)
        self.progress("spin_arm_pwm: %d" % spin_arm_pwm)
        self.disarm_vehicle()

        """arm with switch, record Motor1 SPIN_MIN PWM output and disarm"""
        self.set_rc(8, 2000)
        self.delay_sim_time(spool_delay, reason="motor spool-up")
        self.progress("Waiting for Motor1 to spool up to SPIN_MIN")
        spin_min_pwm = self.wait_servo_channel_value(5, spin_arm_pwm, comparator=operator.gt)
        self.progress("spin_min_pwm: %d" % spin_min_pwm)
        self.set_rc(8, 1000)

        if (spin_arm_pwm >= spin_min_pwm):
            raise PreconditionFailedException("SPIN_MIN pwm not greater than SPIN_ARM pwm")

        # demanding the exact recorded SPIN_MIN value back is a one-LSB
        # race: the output dithers between 1150 and 1151, spin_min_pwm
        # captured whichever of those it first saw, and a later wait
        # which only ever saw the other one timed out with the motor
        # spun up correctly the whole time.  Allow for that one count:
        spun_up_pwm = spin_min_pwm - 1
        self.progress("spun_up_pwm: %d" % spun_up_pwm)

        self.start_subtest("Test auxswitch arming with AirMode Switch")
        for mode in ('QSTABILIZE', 'QACRO'):
            """verify that arming with switch results in higher PWM output"""
            self.progress("Testing %s mode" % mode)
            self.change_mode(mode)
            self.zero_throttle()
            self.progress("Arming with switch at zero throttle")
            self.arm_motors_with_switch(arm_ch)
            self.progress("Waiting for Motor1 to speed up")
            self.wait_servo_channel_value(5, spun_up_pwm, comparator=operator.ge)

            self.progress("Verify that rudder disarm is disabled")
            try:
                self.disarm_motors_with_rc_input()
            except NotAchievedException:
                pass
            if not self.armed():
                raise NotAchievedException("Rudder disarm not disabled")

            self.progress("Disarming with switch")
            self.disarm_motors_with_switch(arm_ch)
            self.progress("Waiting for Motor1 to stop")
            self.wait_servo_channel_value(5, min_pwm, comparator=operator.le)
            self.wait_ready_to_arm()

        self.start_subtest("Verify that arming with switch does not spin motors in other modes")
        # disable compass magnetic field arming check that is triggered by the simulated lean of vehicle
        # this is required because adjusting the AHRS_TRIM values only affects the IMU and not external compasses
        arming_magthresh = self.get_parameter("ARMING_MAGTHRESH")
        self.set_parameter("ARMING_MAGTHRESH", 0)
        # introduce a large attitude error to verify that stabilization is not active
        ahrs_trim_x = self.get_parameter("AHRS_TRIM_X")
        self.set_parameter("AHRS_TRIM_X", math.radians(-60))
        self.wait_roll(60, 1)
        # test all modes except QSTABILIZE, QACRO, AUTO and QAUTOTUNE and QLAND and QRTL
        # QRTL and QLAND aren't tested because we can't arm in that mode
        for mode in (
                'ACRO',
                'AUTOTUNE',
                'AVOID_ADSB',
                'CIRCLE',
                'CRUISE',
                'FBWA',
                'FBWB',
                'GUIDED',
                'LOITER',
                'QHOVER',
                'QLOITER',
                'STABILIZE',
                'TRAINING',
        ):
            self.progress("Testing %s mode" % mode)
            self.change_mode(mode)
            self.zero_throttle()
            self.progress("Arming with switch at zero throttle")
            self.arm_motors_with_switch(arm_ch)
            self.progress("Waiting for Motor1 to (not) speed up")
            self.delay_sim_time(spool_delay, reason="motor spool-up period")
            self.wait_servo_channel_value(5, spin_arm_pwm, comparator=operator.le)
            self.wait_servo_channel_value(6, spin_arm_pwm, comparator=operator.le)
            self.wait_servo_channel_value(7, spin_arm_pwm, comparator=operator.le)
            self.wait_servo_channel_value(8, spin_arm_pwm, comparator=operator.le)

            self.progress("Disarming with switch")
            self.disarm_motors_with_switch(arm_ch)
            self.progress("Waiting for Motor1 to stop")
            self.wait_servo_channel_value(5, min_pwm, comparator=operator.le)
            self.wait_ready_to_arm()
        # remove attitude error and reinstance compass arming check
        self.set_parameter("AHRS_TRIM_X", ahrs_trim_x)
        self.set_parameter("ARMING_MAGTHRESH", arming_magthresh)

        self.start_subtest("verify that AIRMODE auxswitch turns airmode on/off while armed")
        """set  RC7_OPTION to AIRMODE"""
        option_airmode = 84
        self.set_parameter("RC7_OPTION", option_airmode)

        for mode in ('QSTABILIZE', 'QACRO'):
            self.progress("Testing %s mode" % mode)
            self.change_mode(mode)
            self.zero_throttle()
            self.progress("Arming with GCS at zero throttle")
            self.arm_vehicle()

            self.progress("Turn airmode on with auxswitch")
            self.set_rc(7, 2000)
            self.progress("Waiting for Motor1 to speed up")
            self.wait_servo_channel_value(5, spun_up_pwm, comparator=operator.ge)

            self.progress("Turn airmode off with auxswitch")
            self.set_rc(7, 1000)
            self.progress("Waiting for Motor1 to slow down")
            self.wait_servo_channel_value(5, spin_arm_pwm, comparator=operator.le)
            self.disarm_vehicle()
            self.wait_ready_to_arm()

        self.start_subtest("Test GCS arming")
        for mode in ('QSTABILIZE', 'QACRO'):
            self.progress("Testing %s mode" % mode)
            self.change_mode(mode)
            self.zero_throttle()
            self.progress("Arming with GCS at zero throttle")
            self.arm_vehicle()

            self.progress("Turn airmode on with auxswitch")
            self.set_rc(7, 2000)
            self.progress("Waiting for Motor1 to speed up")
            self.wait_servo_channel_value(5, spun_up_pwm, comparator=operator.ge)

            self.disarm_vehicle_expect_fail()
            self.arm_vehicle()

            self.progress("Verify that airmode is still on")
            self.wait_servo_channel_value(5, spun_up_pwm, comparator=operator.ge)
            self.disarm_vehicle(force=True)
            self.wait_ready_to_arm()

    def TestMotorMask(self):
        """Check operation of output_motor_mask"""
        """copter tailsitters will add condition: or (int(self.get_parameter('Q_TAILSIT_MOTMX')) & 1)"""
        if not (int(self.get_parameter('Q_TILT_MASK')) & 1):
            self.progress("output_motor_mask not in use")
            return
        self.progress("Testing output_motor_mask")
        self.wait_ready_to_arm()

        """Default channel for Motor1 is 5"""
        self.progress('Assert that SERVO5 is Motor1')
        assert 33 == self.get_parameter('SERVO5_FUNCTION')

        modes = ('MANUAL', 'FBWA', 'QHOVER')
        for mode in modes:
            self.progress("Testing %s mode" % mode)
            self.change_mode(mode)
            self.arm_vehicle()
            self.progress("Raising throttle")
            self.set_rc(3, 1800)
            self.progress("Waiting for Motor1 to start")
            self.wait_servo_channel_value(5, 1100, comparator=operator.gt)

            self.set_rc(3, 1000)
            self.disarm_vehicle()
            self.wait_ready_to_arm()

    def fly_mission(self, filename, fence=None, height_accuracy=-1):
        """Fly a mission from a file."""
        self.progress("Flying mission %s" % filename)
        num_wp = self.load_mission(filename)
        if self.mavproxy is not None:
            self.mavproxy.send('wp list\n')
        if fence is not None:
            self.load_fence(fence)
        # self.install_terrain_handlers_context()
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_waypoint(1, num_wp-1)
        self.wait_disarmed(timeout=120) # give quadplane a long time to land

    def EXTENDED_SYS_STATE_SLT(self):
        self.set_message_rate_hz(mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 10)
        self.change_mode("QHOVER")
        self.assert_extended_sys_state(mavutil.mavlink.MAV_VTOL_STATE_MC,
                                       mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND)
        self.change_mode("FBWA")
        self.assert_extended_sys_state(mavutil.mavlink.MAV_VTOL_STATE_FW,
                                       mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND)
        self.change_mode("QHOVER")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # should not change just because we arm:
        self.assert_extended_sys_state(mavutil.mavlink.MAV_VTOL_STATE_MC,
                                       mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND)
        self.change_mode("MANUAL")
        self.assert_extended_sys_state(mavutil.mavlink.MAV_VTOL_STATE_FW,
                                       mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND)
        self.change_mode("QHOVER")

        self.progress("Taking off")
        self.set_rc(3, 1750)
        self.wait_altitude(1, 5, relative=True)
        self.assert_extended_sys_state(mavutil.mavlink.MAV_VTOL_STATE_MC,
                                       mavutil.mavlink.MAV_LANDED_STATE_IN_AIR)
        self.wait_altitude(10, 15, relative=True)

        self.progress("Transitioning to fixed wing")
        self.change_mode("FBWA")
        self.set_rc(3, 1900) # apply spurs
        self.wait_extended_sys_state(mavutil.mavlink.MAV_VTOL_STATE_TRANSITION_TO_FW,
                                     mavutil.mavlink.MAV_LANDED_STATE_IN_AIR)
        self.wait_extended_sys_state(mavutil.mavlink.MAV_VTOL_STATE_FW,
                                     mavutil.mavlink.MAV_LANDED_STATE_IN_AIR)

        # fly away from home so QRTL has a full landing approach
        self.wait_distance_to_home(400, 1000, timeout=60)

        # verify vtol_state goes FW -> TRANSITION_TO_MC -> MC during QRTL
        # with nothing else in between.
        self.progress("Commanding QRTL and collecting vtol_state transitions")
        self.context_push()
        self.context_collect('EXTENDED_SYS_STATE')
        self.set_rc(3, 1500)
        self.change_mode("QRTL")
        self.wait_extended_sys_state(mavutil.mavlink.MAV_VTOL_STATE_MC,
                                     mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
                                     timeout=60)
        # Save the sequence of states during the approach to check sequencing later
        messages = self.context_collection('EXTENDED_SYS_STATE')
        self.context_pop()
        self.wait_extended_sys_state(mavutil.mavlink.MAV_VTOL_STATE_MC,
                                     mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND,
                                     timeout=60)
        self.wait_disarmed(timeout=60)

        # Check that the sequence of vtol states during that landing was correct.
        vtol_states = []
        for m in messages:
            if not vtol_states or vtol_states[-1] != m.vtol_state:
                vtol_states.append(m.vtol_state)

        expected = [
            mavutil.mavlink.MAV_VTOL_STATE_FW,
            mavutil.mavlink.MAV_VTOL_STATE_TRANSITION_TO_MC,
            mavutil.mavlink.MAV_VTOL_STATE_MC,
        ]

        state_names = [self.vtol_state_name(s) for s in vtol_states]
        self.progress("vtol_state sequence: %s" % state_names)

        if vtol_states != expected:
            expected_names = [self.vtol_state_name(s) for s in expected]
            raise NotAchievedException(
                "Unexpected vtol_state sequence during QRTL landing: "
                "got %s expected %s" % (state_names, expected_names))

    def EXTENDED_SYS_STATE(self):
        '''Check extended sys state works'''
        self.EXTENDED_SYS_STATE_SLT()

    def QRTLDistanceHandoff(self):
        """Keep flying in RTL while outbound inside the QRTL stopping radius."""
        self.set_parameters({
            "FENCE_ENABLE": 0,
            "FENCE_AUTOENABLE": 0,
            "Q_RTL_MODE": 1,
            "Q_RTL_ALT": 20,
            "RTL_ALTITUDE": 80,
            "RTL_RADIUS": 80,
            "Q_TRANS_DECEL": 0.8,
        })
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1200, 0, 80),
        ])
        self.wait_distance_to_home(195, 220, timeout=100)
        self.change_mode('RTL')

        # The distance trigger is eligible after one second, while the
        # aircraft is still turning back toward home.
        self.delay_sim_time(2, reason="Give the outbound QRTL distance check time to run")
        self.assert_mode_is('RTL')

        self.wait_mode('QRTL', timeout=60)
        self.wait_disarmed(timeout=180)

    def QRTLRadiusHandoffFromHover(self):
        """Switch to QRTL from a hover inside RTL_RADIUS above Q_RTL_ALT."""
        self.set_parameters({
            "Q_RTL_MODE": 1,
            "Q_RTL_ALT": 15,
            "RTL_ALTITUDE": 60,
            "RTL_RADIUS": 75,
        })
        self.takeoff(35, 'QLOITER')
        self.set_rc(2, 1300)
        self.wait_distance_to_home(25, 40, timeout=30)
        self.set_rc(2, 1500)
        self.wait_groundspeed(0, 1)
        self.wait_distance_to_home(25, 60)
        self.wait_altitude(30, 45, relative=True)

        self.change_mode('RTL')
        self.wait_mode('QRTL', timeout=4)
        self.wait_disarmed(timeout=90)

    def QRTLInsideRadiusStaysVTOL(self):
        '''QRTL from a hover inside the VTOL return radius returns in POSITION1, without a fixed-wing approach'''
        # With these parameters the VTOL return radius is 1.5 *
        # RTL_RADIUS = 225m, while poscontrol_init_approach()'s own
        # near-destination threshold is 1.5 * AIRSPEED_CRUISE^2 /
        # (2 * Q_TRANS_DECEL) = 117m.  Hovering between the two must
        # still go straight to POSITION1, not be overridden into an
        # APPROACH (and the AIRBRAKE that follows it).
        self.set_parameters({
            "RTL_RADIUS": 150,
            "Q_TRANS_DECEL": 4,
            "Q_RTL_ALT": 40,
        })

        def return_from_hover(alt, expect_climb):
            self.takeoff(alt, 'QLOITER', timeout=60)
            self.set_rc(2, 1100)
            self.wait_distance_to_home(150, 190, timeout=120)
            self.set_rc(2, 1500)
            self.wait_groundspeed(0, 1, timeout=60)
            self.wait_distance_to_home(130, 210)

            self.context_push()
            self.context_collect('STATUSTEXT')
            self.change_mode('QRTL')
            if expect_climb:
                # the radius check in ModeQRTL::run() fires when the climb is done
                self.wait_altitude(27, 50, relative=True, timeout=60)
            self.wait_statustext('VTOL position1 d=', check_context=True, timeout=60)
            self.wait_statustext('VTOL position2 started', check_context=True, timeout=120)
            for m in self.context_collection('STATUSTEXT'):
                if 'VTOL airbrake' in m.text:
                    raise NotAchievedException(
                        "QRTL inside the return radius did a fixed-wing approach (%s)" % m.text)
            self.context_pop()
            self.wait_disarmed(timeout=120)
            self.zero_throttle()

        self.start_subtest("QRTL entered above the home cone (ModeQRTL::_enter)")
        return_from_hover(45, expect_climb=False)

        self.start_subtest("QRTL entered below the home cone, after the climb (ModeQRTL::run)")
        return_from_hover(10, expect_climb=True)

    def QRTLGradualAltDescent(self):
        '''check gradual descent to RTL_ALTITUDE in QRTL'''
        qrtl_alt = 20
        rtl_altitude = 60
        self.set_parameters({
            "Q_RTL_ALT": qrtl_alt,
            "RTL_ALTITUDE": rtl_altitude,
            # decelerate gently, so the airbrake stage starts a long way
            # out.  That is where the approach altitude profile hands back
            # to the generic waypoint target, and any step in the target
            # altitude at that handover shows up clearly
            "Q_TRANS_DECEL": 0.6,
        })

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1500, 0, 100),
        ])

        self.wait_current_waypoint(2)

        # get well away from home, cruising at the mission altitude, so
        # QRTL's approach-phase ramp still has a long way to run
        self.wait_distance_to_home(900, 1000, timeout=180)

        entry_alt = self.get_altitude(relative=True)
        self.progress("Entering QRTL at altitude %.1fm" % entry_alt)
        self.change_mode('QRTL')

        # entry_alt (~100m) is well above RTL_ALTITUDE (60m).  Track the
        # altitude the fixed wing controller is actually chasing,
        # reconstructed from NAV_CONTROLLER_OUTPUT.alt_error, which is
        # (target - current) for as long as the fixed wing controller owns
        # altitude.  That covers the approach and the airbrake stage, up to
        # the handover to the VTOL position controller at QPOS_POSITION1,
        # after which alt_error means something else entirely.
        #
        # The target must ease down from entry_alt towards RTL_ALTITUDE
        # rather than snapping down while still ~900m short of home, must
        # not step at any point (in particular at the approach to airbrake
        # handover), and must actually make progress downwards - simply
        # holding entry_alt for ever is not a gradual descent.
        min_progress = 20           # m, target must come down at least this far

        class MonitorQRTLDescentRate(vehicle_test_suite.TestSuite.MessageHook):
            '''watches NAV_CONTROLLER_OUTPUT/GLOBAL_POSITION_INT and makes
            sure the QRTL approach altitude target eases down continuously,
            without stepping, towards RTL_ALTITUDE'''
            def __init__(self, suite, entry_alt, max_step_rate=5, max_step_fixed=2,
                         start_band=10):
                super(MonitorQRTLDescentRate, self).__init__(suite)
                # max_step_rate: m/s, target may not chase faster than this
                # max_step_fixed: m, allowed on top of max_step_rate * dt
                # start_band: m, how close to entry_alt the ramp's first
                # target must be for monitoring to start
                self.max_step_rate = max_step_rate
                self.max_step_fixed = max_step_fixed
                self.start_band = start_band
                self.entry_alt = entry_alt
                self.alt = entry_alt
                self.prev_target = None
                self.prev_t = None
                self.target = None
                self.started = False

            def process(self, mav, m):
                m_type = m.get_type()
                if m_type == 'GLOBAL_POSITION_INT':
                    self.alt = m.relative_alt * 0.001
                    return
                if m_type != 'NAV_CONTROLLER_OUTPUT':
                    return

                now = self.suite.get_sim_time_cached()
                self.target = self.alt + m.alt_error
                if not self.started:
                    # the first cycle after the mode change can still
                    # report alt_error against Q_RTL_ALT, before the
                    # approach ramp has a target of its own.  That is one
                    # sample of (entry_alt - Q_RTL_ALT), here 80m, and it
                    # is not the stepping this test looks for; start once
                    # the ramp owns the target.  Failing to start at all
                    # is caught after the hook is removed.
                    if abs(self.target - self.entry_alt) > self.start_band:
                        return
                    self.started = True
                if self.prev_target is not None:
                    dt = now - self.prev_t
                    step = abs(self.target - self.prev_target)
                    max_step = self.max_step_fixed + self.max_step_rate * dt
                    self.progress("QRTL descent: alt=%.1f target=%.1f step=%.1f" %
                                  (self.alt, self.target, step))
                    if step > max_step:
                        raise NotAchievedException(
                            "QRTL target altitude stepped by %.1fm in %.2fs "
                            "(max %.1fm), expected a continuous descent" %
                            (step, dt, max_step))
                self.prev_target = self.target
                self.prev_t = now

        self.context_push()
        monitor = MonitorQRTLDescentRate(self, entry_alt)
        self.install_message_hook_context(monitor)
        # the VTOL position controller taking over altitude marks the end
        # of the approach-phase ramp this test is checking
        self.wait_statustext('VTOL position1', timeout=300)
        self.context_pop()

        if monitor.target is None:
            raise NotAchievedException("Never saw a target altitude")
        if not monitor.started:
            raise NotAchievedException(
                "QRTL never set an approach target within %.1fm of the entry "
                "altitude (%.1fm); last target was %.1fm" %
                (monitor.start_band, entry_alt, monitor.target))
        if monitor.target > entry_alt - min_progress:
            raise NotAchievedException(
                "QRTL target altitude only came down from %.1fm to %.1fm, "
                "expected at least %.1fm of descent" %
                (entry_alt, monitor.target, min_progress))

        # let it continue home, transition and land normally
        self.wait_altitude(-5, 1, relative=True, timeout=240)
        self.wait_disarmed(timeout=60)

    def QRTLGradualAltDescentTerrain(self):
        '''check QRTL's approach altitude ramp is computed in the correct
        altitude frame when QRTL is terrain following'''
        self.install_terrain_handlers_context()

        qrtl_alt = 20
        rtl_altitude = 60
        self.set_parameters({
            "TERRAIN_ENABLE": 1,
            "TERRAIN_FOLLOW": 1 << 9,  # bit 9 is QRTL
            "TERRAIN_OPTIONS": 1 << 2,  # accept the cached terrain data as-is
            "TERRAIN_LOOKAHD": 0,  # isolate the approach ramp; no lookahead confound
            "ALT_SLOPE_MIN": 1,  # ensure the gradual ramp is used, not an immediate jump
            "Q_RTL_ALT": qrtl_alt,
            "RTL_ALTITUDE": rtl_altitude,
            "Q_TRANS_DECEL": 0.6,
        })

        # move home to CMAC: the default QuadPlane test location is very
        # flat, and this test needs real, cached-locally terrain relief
        # to distinguish correct from buggy behaviour
        self.customise_SITL_commandline(["--home", "-35.362938,149.165085,585,354"])

        # fly west, where the ground rises steadily away from home for a
        # couple of kilometres, so the QRTL destination (home) ends up
        # well below the point the approach starts from
        homeloc = self.home_position_as_location()
        far_loc = self.offset_location_ne(homeloc, 0, -2000)

        # prime the terrain database along the route before arming, or
        # the prearm terrain check will never clear
        tstart = self.get_sim_time()
        while True:
            if self.get_sim_time_cached() - tstart > 60:
                raise NotAchievedException("Did not get required terrain data")
            pending = 0
            for i in range(11):
                lat = homeloc.lat + i * (far_loc.lat - homeloc.lat) / 10
                lon = homeloc.lng + i * (far_loc.lng - homeloc.lng) / 10
                self.mav.mav.terrain_check_send(int(lat*1e7), int(lon*1e7))
                report = self.assert_receive_message('TERRAIN_REPORT', timeout=60)
                pending += report.pending
            self.progress("Terrain pending=%u" % pending)
            if pending == 0:
                break

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, -2000, 100),
        ])

        self.wait_current_waypoint(2)
        self.wait_distance_to_home(1500, 1600, timeout=180)

        entry_agl = self.get_altitude(altitude_source="TERRAIN_REPORT.current_height")
        self.progress("Entering QRTL at %.1fm AGL" % entry_agl)
        self.change_mode('QRTL')

        # the approach ramp must start from where the aircraft actually
        # is. If its initial excess-height figure is computed in the
        # wrong altitude frame (absolute rather than terrain-relative)
        # the sloping ground between here and home biases it by the
        # ground-height difference between the two points, and
        # alt_error jumps by roughly that amount the moment QRTL is
        # entered instead of starting near zero
        class MonitorQRTLTerrainEntryError(vehicle_test_suite.TestSuite.MessageHook):
            '''watches NAV_CONTROLLER_OUTPUT.alt_error right after QRTL is
            entered over sloping terrain; a large jump means the approach
            ramp mixed absolute and terrain-relative altitude frames'''
            def __init__(self, suite, max_entry_error=8):
                super(MonitorQRTLTerrainEntryError, self).__init__(suite)
                self.max_entry_error = max_entry_error  # metres
                self.seen_sample = False
                # consecutive samples over the limit; see need_consecutive
                self.over = 0
                # one sample is not enough to fail on: the ramp is set up
                # on the first controller iteration after the mode
                # change, so a NAV_CONTROLLER_OUTPUT emitted in the entry
                # tick itself still carries the pre-ramp target - the
                # whole Q_RTL_ALT gap - and arrives here if it was still
                # queued when the hook went in.  A ramp which really
                # mixed frames biases every sample in the window, not
                # one, so requiring two in a row costs no sensitivity.
                self.need_consecutive = 2

            def process(self, mav, m):
                if m.get_type() != 'NAV_CONTROLLER_OUTPUT':
                    return
                self.seen_sample = True
                self.progress("QRTL terrain entry: alt_error=%.1f" % m.alt_error)
                if abs(m.alt_error) <= self.max_entry_error:
                    self.over = 0
                    return
                self.over += 1
                if self.over < self.need_consecutive:
                    return
                raise NotAchievedException(
                    "QRTL target altitude jumped by %.1fm on entry over "
                    "sloping terrain (max %.1fm, %u samples in a row); the "
                    "approach ramp is mixing altitude frames" %
                    (m.alt_error, self.max_entry_error, self.over))

        self.context_push()
        # drop whatever is already buffered, so the monitor starts from
        # messages the vehicle sent after it entered the mode
        self.drain_mav()
        monitor = MonitorQRTLTerrainEntryError(self)
        self.install_message_hook_context(monitor)
        self.delay_sim_time(5, reason="sample QRTL entry altitude error")
        self.context_pop()

        if not monitor.seen_sample:
            raise NotAchievedException("Never saw a NAV_CONTROLLER_OUTPUT sample")

        # let it continue home, transition and land normally
        self.wait_disarmed(timeout=300)

    def QAUTOTUNE(self):
        '''test Plane QAutoTune mode'''

        # adjust tune so QAUTOTUNE can cope
        self.set_parameters({
            "Q_AUTOTUNE_AGGR": 0.1,
            "Q_AUTOTUNE_MIN_D": 0.0004,
            "Q_A_RAT_RLL_P" : 0.15,
            "Q_A_RAT_RLL_I" : 0.25,
            "Q_A_RAT_RLL_D" : 0.002,
            "Q_A_RAT_PIT_P" : 0.15,
            "Q_A_RAT_PIT_I" : 0.25,
            "Q_A_RAT_PIT_D" : 0.002,
            "Q_A_RAT_YAW_P" : 0.18,
            "Q_A_RAT_YAW_I" : 0.018,
            "Q_A_ANG_RLL_P" : 4.5,
            "Q_A_ANG_PIT_P" : 4.5,
            })

        # this is a list of all parameters modified by QAUTOTUNE.  Set
        # them so that when the context is popped we get the original
        # values back:
        parameter_values = self.get_parameters([
            "Q_A_RAT_RLL_P",
            "Q_A_RAT_RLL_I",
            "Q_A_RAT_RLL_D",
            "Q_A_ANG_RLL_P",
            "Q_A_ACC_R_MAX",
            "Q_A_ACC_P_MAX",
            "Q_A_ACC_Y_MAX",
            "Q_A_RAT_PIT_P",
            "Q_A_RAT_PIT_I",
            "Q_A_RAT_PIT_D",
            "Q_A_ANG_PIT_P",
            "Q_A_RAT_YAW_P",
            "Q_A_RAT_YAW_I",
            "Q_A_RAT_YAW_FLTE",
            "Q_A_ANG_YAW_P",
        ])
        self.set_parameters(parameter_values)

        self.takeoff(15, mode='GUIDED')
        self.set_rc(3, 1500)
        self.change_mode("QLOITER")
        tstart = self.get_sim_time()
        self.context_collect('STATUSTEXT')
        self.change_mode("QAUTOTUNE")
        self.wait_text(
            "AutoTune: (Success|Failed to level).*",
            timeout=5000,
            check_context=True,
            regex=True,
        )
        if self.re_match.group(1) != "Success":
            raise NotAchievedException("autotune did not succeed")
        now = self.get_sim_time()
        self.progress("AUTOTUNE OK (%u seconds)" % (now - tstart))
        self.context_clear_collection('STATUSTEXT')

        self.progress("Landing to save gains")
        self.set_rc(3, 1200)
        self.wait_speed_vector(
            Vector3(float('nan'), float('nan'), 1.4),
            timeout=5,
        )
        self.wait_speed_vector(
            Vector3(0.0, 0.0, 0.0),
            timeout=20,
        )
        distance = self.distance_to_home()
        if distance > 20:
            raise NotAchievedException("wandered from home (distance=%f)" %
                                       (distance,))
        self.set_rc(3, 1000)
        tstart = self.get_sim_time()
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > 500:
                raise NotAchievedException("Did not get success message")
            self.send_mavlink_disarm_command()
            try:
                self.wait_text(
                    "AutoTune: Saved gains for Roll Pitch Yaw.*",
                    timeout=0.5,
                    check_context=True,
                    regex=True,
                    )
            except AutoTestTimeoutException:
                continue
            break

        self.wait_disarmed()
        self.reboot_sitl()  # far from home

    def QAUTOTUNEYawRepoint(self):
        '''check QAutoTune survives a slow position-hold yaw re-point'''
        # beyond 5m of drift position hold commands a yaw re-point; the
        # low yaw acceleration here makes its traverse outlast the
        # failed-to-level timeout while staying under the rate-based
        # deferral threshold
        self.set_parameters({
            "Q_A_ACC_Y_MAX": 5,
            "Q_AUTOTUNE_AXES": 3,  # roll and pitch only
            # adjust tune so QAUTOTUNE can cope:
            "Q_AUTOTUNE_AGGR": 0.1,
            "Q_AUTOTUNE_MIN_D": 0.0004,
            "Q_A_RAT_RLL_P": 0.15,
            "Q_A_RAT_RLL_I": 0.25,
            "Q_A_RAT_RLL_D": 0.002,
            "Q_A_RAT_PIT_P": 0.15,
            "Q_A_RAT_PIT_I": 0.25,
            "Q_A_RAT_PIT_D": 0.002,
            "Q_A_RAT_YAW_P": 0.18,
            "Q_A_RAT_YAW_I": 0.018,
            "Q_A_ANG_RLL_P": 4.5,
            "Q_A_ANG_PIT_P": 4.5,
        })

        self.takeoff(15, mode='GUIDED')
        self.hover()
        self.change_mode("QLOITER")

        # record how far the vehicle drifts and yaws away from where
        # autotune starts, so the test fails if the re-point it exists
        # for stops happening, rather than passing without exercising it
        start_pos = self.assert_receive_message('GLOBAL_POSITION_INT')
        start_yaw = math.degrees(self.assert_receive_message('ATTITUDE').yaw)
        extremes = {"drift": 0.0, "yaw_change": 0.0}

        def record_extremes(mav, m):
            t = m.get_type()
            if t == 'GLOBAL_POSITION_INT':
                extremes["drift"] = max(extremes["drift"], self.get_distance_int(start_pos, m))
            elif t == 'ATTITUDE':
                change = abs((math.degrees(m.yaw) - start_yaw + 180) % 360 - 180)
                extremes["yaw_change"] = max(extremes["yaw_change"], change)

        self.context_push()
        self.install_message_hook_context(record_extremes)
        tstart = self.get_sim_time()
        self.context_collect('STATUSTEXT')
        self.change_mode("QAUTOTUNE")
        self.wait_text(
            "AutoTune: (Success|Failed to level).*",
            timeout=5000,
            check_context=True,
            regex=True,
        )
        self.context_pop()
        self.progress("drifted up to %.1fm and yawed up to %.0fdeg from the start" %
                      (extremes["drift"], extremes["yaw_change"]))
        if self.re_match.group(1) != "Success":
            raise NotAchievedException("autotune did not succeed")
        # position hold only re-points beyond 5m of drift, and then by
        # at least 90deg while tuning pitch (seen: 11.2m, 140deg)
        if extremes["drift"] < 5:
            raise NotAchievedException("only drifted %.1fm; no yaw re-point was exercised" %
                                       extremes["drift"])
        if extremes["yaw_change"] < 90:
            raise NotAchievedException("only yawed %.0fdeg; no large yaw re-point was exercised" %
                                       extremes["yaw_change"])
        self.progress("AUTOTUNE OK (%u seconds)" % (self.get_sim_time() - tstart))

        # leave QAUTOTUNE before disarming so the tuned gains are not saved
        self.change_mode("QLOITER")
        self.disarm_vehicle(force=True)
        self.reboot_sitl()  # may have drifted far from home

    def hover(self, hover_throttle=1500):
        self.set_rc(3, hover_throttle)

    def takeoff(self, height, mode, timeout=30):
        """climb to specified height and set throttle to 1500"""
        self.set_current_waypoint(0, check_afterwards=False)
        self.change_mode(mode)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        if mode == 'GUIDED':
            self.user_takeoff(alt_min=height, timeout=timeout)
            return
        self.set_rc(3, 1800)
        self.wait_altitude(height,
                           height+5,
                           relative=True,
                           timeout=timeout)
        self.set_rc(3, 1500)

    def do_RTL(self):
        self.change_mode("QRTL")
        self.wait_altitude(-5, 1, relative=True, timeout=60)
        self.wait_disarmed()
        self.zero_throttle()

    def fly_home_land_and_disarm(self, timeout=30):
        self.context_push()
        self.change_mode('LOITER')
        self.set_parameter('RTL_AUTOLAND', 2)
        filename = "QuadPlaneDalbyRTL.txt"
        self.progress("Using %s to fly home" % filename)
        self.load_generic_mission(filename)
        self.send_cmd_do_set_mode("RTL")
        self.wait_mode('AUTO')
        self.wait_current_waypoint(4)
        self.wait_statustext('Land descend started')
        self.wait_statustext('Land final started', timeout=60)
        self.wait_disarmed(timeout=timeout)
        self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
        # the following command is accepted, but doesn't actually
        # work!  Should be able to remove check_afterwards!
        self.set_current_waypoint(0, check_afterwards=False)
        self.change_mode('MANUAL')
        self.context_pop()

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

    def CompassLearnCopyFromEKFAffinity(self):
        '''check EKF-learned offsets are saved for several compasses at once'''
        # A pure fixed-wing never satisfies the finalInflightMagInit
        # condition in NavEKF3_core::getMagOffsets(): the block that
        # requests the in-flight mag/yaw reset is guarded by
        # !assume_zero_sideslip() (AP_NavEKF3_MagFusion.cpp), which is
        # false while flying forward.  A quadplane in a VTOL mode is not
        # "fly forward", so taking off in QLOITER does get the reset done;
        # it then persists, as only onGround clears it and that stays
        # false while armed.
        #
        # With EK3 compass affinity each core is pinned to its own compass
        # (AP_NavEKF3_Measurements.cpp update_mag_selection) and the
        # frontend asks every core for each instance in turn, so a single
        # disarm can save offsets for more than one compass.
        self.set_parameters({
            "EK3_AFFINITY": 4,  # 4 is EnableCompassAffinity
            "EK3_IMU_MASK": 3,  # two IMUs, so two cores, so two compasses
        })
        self.reboot_sitl()

        self.takeoff(30, 'QLOITER')

        # the firmware is about to learn and save these, so set them to
        # the values they already have; that way the suite knows what to
        # restore them to at context pop time.  set_and_save_offsets()
        # writes all three axes, not just the one we assert on:
        self.set_parameters(self.get_parameters([
            "COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z",
            "COMPASS_OFS2_X", "COMPASS_OFS2_Y", "COMPASS_OFS2_Z",
            "COMPASS_OFS3_X", "COMPASS_OFS3_Y", "COMPASS_OFS3_Z",
        ]))
        new_compass_ofs_x = 200
        new_compass2_ofs_x = -150
        self.set_parameters({
            "SIM_MAG1_OFS_X": new_compass_ofs_x,
            "SIM_MAG2_OFS_X": new_compass2_ofs_x,
        })
        self.set_parameter("COMPASS_LEARN", 2)  # 2 is Copy-from-EKF

        # transition to fixed wing and get some height to play with:
        self.change_mode('FBWA')
        self.set_rc(3, 2000)
        self.wait_altitude(250, 350, relative=True, timeout=300)

        # rolling and looping gives the roll and pitch diversity needed to
        # separate the body-frame biases from the earth field estimate;
        # there's a 5e-6 variance check before the offsets are good!
        for _ in range(8):
            self.progress("Starting roll")
            self.change_mode('MANUAL')
            self.set_rc(1, 1000)
            self.wait_roll(-150, accuracy=90)
            self.wait_roll(150, accuracy=90)
            self.wait_roll(0, accuracy=90)
            self.set_rc(1, 1500)
            self.change_mode('FBWA')
            self.wait_level_flight()

            self.progress("Starting loop")
            self.change_mode('MANUAL')
            self.set_rc(2, 1000)
            self.wait_pitch(-60, accuracy=20)
            self.wait_pitch(0, accuracy=20)
            self.set_rc(2, 1500)
            self.change_mode('FBWA')
            self.wait_level_flight()

            self.wait_altitude(250, 400, relative=True, timeout=300)

        self.set_rc(3, 1500)

        # land in a VTOL mode and disarm; we are high and a long way from
        # home after all of that, so this is not quick:
        self.change_mode('QRTL')
        self.wait_disarmed(timeout=600)
        # both compasses should have been learned and saved on that disarm:
        expected_offsets = {
            "COMPASS_OFS_X": new_compass_ofs_x,
            "COMPASS_OFS2_X": new_compass2_ofs_x,
        }
        self.assert_parameter_values(expected_offsets, epsilon=30)
        self.assert_EV_count(EKF_MAG_OFFSETS_SAVED, 1)
        self.reboot_sitl()
        self.assert_parameter_values(expected_offsets, epsilon=30)

    def fly_left_circuit(self):
        """Fly a left circuit, 200m on a side."""
        self.mavproxy.send('switch 4\n')
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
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
        self.change_mode('QHOVER')
        self.set_rc(3, 1100)
        self.wait_altitude(10, 15,
                           relative=True,
                           timeout=60)
        self.set_rc(3, 1500)

    def hover_and_check_matched_frequency(self, dblevel=-15, minhz=200, maxhz=300, fftLength=32, peakhz=None):

        # find a motor peak
        self.takeoff(10, mode="QHOVER")

        hover_time = 15
        tstart = self.get_sim_time()
        self.progress("Hovering for %u seconds" % hover_time)
        while self.get_sim_time_cached() < tstart + hover_time:
            self.assert_receive_message('ATTITUDE')
        vfr_hud = self.assert_receive_message('VFR_HUD')
        tend = self.get_sim_time()

        self.do_RTL()
        psd = self.mavfft_fttd(1, 0, tstart * 1.0e6, tend * 1.0e6)

        # batch sampler defaults give 1024 fft and sample rate of 1kz so roughly 1hz/bin
        scale = 1000. / 1024.
        sminhz = int(minhz * scale)
        smaxhz = int(maxhz * scale)
        freq = psd["F"][numpy.argmax(psd["X"][sminhz:smaxhz]) + sminhz]
        peakdb = numpy.amax(psd["X"][sminhz:smaxhz])
        if peakdb < dblevel or (peakhz is not None and abs(freq - peakhz) / peakhz > 0.05):
            raise NotAchievedException("No motor peak, found %fHz at %fdB" % (freq, peakdb))
        else:
            self.progress("motor peak %fHz, thr %f%%, %fdB" % (freq, vfr_hud.throttle, peakdb))

        # we have a peak make sure that the FFT detected something close
        # logging is at 10Hz
        mlog = self.dfreader_for_current_onboard_log()
        # accuracy is determined by sample rate and fft length, given our use of quinn we could probably use half of this
        freqDelta = 1000. / fftLength
        pkAvg = freq
        freqs = []

        while True:
            m = mlog.recv_match(
                type='FTN1',
                blocking=True,
                condition="FTN1.TimeUS>%u and FTN1.TimeUS<%u" % (tstart * 1.0e6, tend * 1.0e6))
            if m is None:
                break
            freqs.append(m.PkAvg)

        # peak within resolution of FFT length
        pkAvg = numpy.median(numpy.asarray(freqs))
        if abs(pkAvg - freq) > freqDelta:
            raise NotAchievedException("FFT did not detect a motor peak at %f, found %f, wanted %f" % (dblevel, pkAvg, freq))

        return freq

    def GyroFFT(self):
        """Use dynamic harmonic notch to control motor noise."""
        # basic gyro sample rate test
        self.progress("Flying with gyro FFT - Gyro sample rate")

        # magic tridge EKF type that dramatically speeds up the test
        self.set_parameters({
            "AHRS_EKF_TYPE": 10,

            "INS_LOG_BAT_MASK": 3,
            "INS_LOG_BAT_OPT": 0,
            "INS_GYRO_FILTER": 100,
            "LOG_BITMASK": 45054,
            "LOG_DISARMED": 0,
            "SIM_DRIFT_SPEED": 0,
            "SIM_DRIFT_TIME": 0,
            # enable a noisy motor peak
            "SIM_GYR1_RND": 20,
            # enabling FFT will also enable the arming check: self-testing the functionality
            "FFT_ENABLE": 1,
            "FFT_MINHZ": 80,
            "FFT_MAXHZ": 350,
            "FFT_SNR_REF": 10,
            "FFT_WINDOW_SIZE": 128,
            "FFT_WINDOW_OLAP": 0.75,
        })
        # Step 1: inject a very precise noise peak at 250hz and make sure the in-flight fft
        # can detect it really accurately. For a 128 FFT the frequency resolution is 8Hz so
        # a 250Hz peak should be detectable within 5%
        self.set_parameters({
            "SIM_VIB_FREQ_X": 250,
            "SIM_VIB_FREQ_Y": 250,
            "SIM_VIB_FREQ_Z": 250,
        })
        self.reboot_sitl()

        # find a motor peak
        self.hover_and_check_matched_frequency(-15, 100, 350, 128, 250)

        # Step 2: inject actual motor noise and use the standard length FFT to track it
        self.set_parameters({
            "SIM_VIB_MOT_MAX": 350,
            "FFT_WINDOW_SIZE": 32,
            "FFT_WINDOW_OLAP": 0.5,
        })
        self.reboot_sitl()
        # find a motor peak
        freq = self.hover_and_check_matched_frequency(-15, 200, 300, 32)

        # Step 3: add a FFT dynamic notch and check that the peak is squashed
        self.set_parameters({
            "INS_LOG_BAT_OPT": 2,
            "INS_HNTCH_ENABLE": 1,
            "INS_HNTCH_FREQ": freq,
            "INS_HNTCH_REF": 1.0,
            "INS_HNTCH_ATT": 50,
            "INS_HNTCH_BW": freq/2,
            "INS_HNTCH_MODE": 4,
        })
        self.reboot_sitl()

        self.takeoff(10, mode="QHOVER")
        # let the vehicle settle into a stable hover before measuring, so the
        # climb-out transient does not leak into the noise-suppression FFT
        self.wait_altitude(8, 12, relative=True, minimum_duration=10)
        hover_time = 15
        ignore_bins = 20

        self.progress("Hovering for %u seconds" % hover_time)
        tstart = self.get_sim_time()
        while self.get_sim_time_cached() < tstart + hover_time:
            self.assert_receive_message('ATTITUDE')
        tend = self.get_sim_time()

        self.do_RTL()
        psd = self.mavfft_fttd(1, 0, tstart * 1.0e6, tend * 1.0e6)
        freq = psd["F"][numpy.argmax(psd["X"][ignore_bins:]) + ignore_bins]
        peakdB = numpy.amax(psd["X"][ignore_bins:])
        if peakdB < -10:
            self.progress("No motor peak, %f at %f dB" % (freq, peakdB))
        else:
            raise NotAchievedException("Detected peak at %f Hz of %.2f dB" % (freq, peakdB))

        # Step 4: take off as a copter land as a plane, make sure we track
        self.progress("Flying with gyro FFT - vtol to plane")
        self.load_mission("quadplane-gyro-mission.txt")
        if self.mavproxy is not None:
            self.mavproxy.send('wp list\n')
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_waypoint(1, 7, max_dist_to_final_wp_m=60, timeout=1200)
        self.wait_disarmed(timeout=120) # give quadplane a long time to land

        # prevent update parameters from messing with the settings when we pop the context
        self.set_parameter("FFT_ENABLE", 0)
        self.reboot_sitl()

    def StoppedMotorVibration(self):
        '''SITL motor vibration must stop with the motors, not freeze as an IMU bias'''
        self.set_parameters({
            # the vibration amplitude is scaled by the sensor noise
            "SIM_GYR1_RND": 20,
            "SIM_GYR2_RND": 20,
            "SIM_ACC1_RND": 5,
            "SIM_ACC2_RND": 5,
            "SIM_VIB_MOT_MAX": 350,
        })

        # take off in VTOL, then fly away as a plane so the lift motors stop
        self.takeoff(50, mode="QHOVER", timeout=120)
        # a crash would make VTOL assist restart the lift motors, which hides the bias
        self.install_message_hook_context(vehicle_test_suite.TestSuite.FailFastStatusText(self, "SIM Hit ground"))
        self.set_rc(3, 1800)
        self.change_mode("FBWA")
        self.wait_servo_channel_value(
            5,
            self.get_parameter("Q_M_PWM_MIN"),
            timeout=30,
            comparator=operator.eq,
        )

        # Once the lift motors have stopped, the average of the last 200
        # samples of both gyros must stay about zero, and of both
        # accelerometers about zero sideways, for a while.  A stopped motor
        # used to keep its last vibration phase, which added a constant
        # offset that depends on the phase where each motor stopped.
        window_size = 200
        max_gyro_bias = 0.01  # rad/s
        max_acc_bias = 0.1  # m/s/s
        hold_time = 20  # s
        windows = {
            "RAW_IMU": collections.deque(maxlen=window_size),
            "SCALED_IMU2": collections.deque(maxlen=window_size),
        }
        tstart = self.get_sim_time()
        in_limits_since = None
        details = []
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > 80:
                raise NotAchievedException("Stopped motors still bias the IMU: %s" % details)
            worst = 0  # the largest bias relative to its limit
            details = []
            for msg_name, window in windows.items():
                m = self.assert_receive_message(msg_name)
                window.append((m.xgyro, m.ygyro, m.zgyro, m.yacc))
                if len(window) < window_size:
                    worst = math.inf
                    continue
                means = [sum(sample[i] for sample in window) / window_size for i in range(4)]
                # the gyro in these messages is in mrad/s, the accel in milli-g
                biases = {
                    "x gyro": (means[0] * 0.001, max_gyro_bias),
                    "y gyro": (means[1] * 0.001, max_gyro_bias),
                    "z gyro": (means[2] * 0.001, max_gyro_bias),
                    "y accel": (means[3] * 0.001 * 9.80665, max_acc_bias),
                }
                for name, (value, limit) in biases.items():
                    worst = max(worst, abs(value) / limit)
                    details.append("%s %s %f" % (msg_name, name, value))
            if worst > 1:
                in_limits_since = None
            elif in_limits_since is None:
                in_limits_since = now
            elif now - in_limits_since >= hold_time:
                break
        self.progress("Level flight bias settled: %s" % details)

        self.disarm_vehicle(force=True)

    def PIDTuning(self):
        '''Test PID Tuning'''
        self.change_mode("FBWA") # we don't update PIDs in MANUAL
        super(AutoTestQuadPlane, self).PIDTuning()

    def ParameterChecks(self):
        '''basic parameter checks'''
        self.test_parameter_checks_poscontrol("Q_P")

        self.context_push()
        self.set_parameters({
            "Q_RTL_MODE": 1,
            "RTL_AUTOLAND": 2,
        })
        self.assert_prearm_failure("unset one of RTL_AUTOLAND or Q_RTL_MODE")
        self.context_pop()
        self.wait_ready_to_arm()

    def rc_defaults(self):
        ret = super(AutoTestQuadPlane, self).rc_defaults()
        ret[3] = 1000
        return ret

    def default_mode(self):
        return "MANUAL"

    def disabled_tests(self):
        return {
            "FRSkyPassThrough": "Currently failing",
            "ConfigErrorLoop": "failing because RC values not settable",
            "KalaupapaCanyonRun": "long-running scenic mission; run explicitly",
            "VTOLMissionItemTypes": "flies missions for MAVProxy's drawing tests; run explicitly",
        }

    def BootInAUTO(self):
        '''Test behaviour when booting in auto'''
        self.load_mission("mission.txt")
        self.set_parameters({
        })
        self.set_rc(5, 1000)
        self.wait_mode('AUTO')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.wait_current_waypoint(1, timeout=30)
        self.arm_vehicle()
        self.wait_altitude(9, 11, relative=True)  # value from mission file is 10
        distance = self.distance_to_home()
        # this distance check is very, very loose.  At time of writing
        # the vehicle actually pitches ~6 degrees on trakeoff,
        # wandering over 1m.
        if distance > 2:
            raise NotAchievedException("wandered from home (distance=%f)" %
                                       (distance,))
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=60)

    def PilotYaw(self):
        '''Test pilot yaw in various modes'''
        self.takeoff(10, mode="QLOITER")
        self.set_parameter("STICK_MIXING", 0)
        self.set_rc(4, 1700)
        for mode in "QLOITER", "QHOVER":
            self.wait_heading(45)
            self.wait_heading(90)
            self.wait_heading(180)
            self.wait_heading(275)
        self.set_rc(4, 1500)
        self.do_RTL()

    def FwdThrInVTOL(self):
        '''test use of fwd motor throttle into wind'''
        self.set_parameters({"SIM_WIND_SPD": 25, # need very strong wind for this test
                             "SIM_WIND_DIR": 360,
                             "Q_WVANE_ENABLE": 1,
                             "Q_WVANE_GAIN": 1,
                             "STICK_MIXING": 0,
                             "Q_FWD_THR_USE": 2})

        self.takeoff(10, mode="QLOITER")
        self.set_rc(2, 1000)
        self.delay_sim_time(10, reason="forward movement into wind")
        # Check that it is using some forward throttle.  Average rather
        # than taking one instant: the demand is still settling here and
        # a failing run sampled 1125 out of a swing which reached 1057
        # low and 1666 high.  Traced over 40s it sits at ~1185 (1181 to
        # 1199), so the mean is a stable 35us clear of the threshold
        # while a vehicle not using its forward motor is still ~1000.
        samples = []
        for _ in range(20):
            samples.append(self.get_servo_channel_value(3))
            self.delay_sim_time(0.25, reason="fwd throttle sampling interval")
        fwd_thr_pwm = sum(samples) / len(samples)
        self.progress("fwd thr mean=%.1f min=%u max=%u" %
                      (fwd_thr_pwm, min(samples), max(samples)))
        if fwd_thr_pwm < 1150 :
            raise NotAchievedException("fwd motor pwm command low, want >= 1150 got %f" % (fwd_thr_pwm))
        # Check that pitch is on limit.  Wait for it rather than taking
        # one instant: a single sample has been caught at -5.45 and at
        # +0.05 in overnight runs, either side of the wanted -3.0, which
        # is a vehicle which has not settled on the limit rather than one
        # sitting off it.  Once it is there it is very steady - 201
        # samples over 20s measured -3.03 to -2.97, mean -3.00 - so
        # holding +-0.5 for five seconds asks nothing of a vehicle which
        # has arrived, while still failing one which never does.
        self.wait_pitch(-3.0, 0.5, minimum_duration=5, timeout=30)
        self.set_rc(2, 1500)
        self.delay_sim_time(5, reason="position to stabilise")
        loc1 = self.get_location()
        self.set_parameter("SIM_ENGINE_FAIL", 1 << 2) # simulate a complete loss of forward motor thrust
        self.delay_sim_time(20, reason="engine failure effect")
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=60)
        loc2 = self.get_location()
        position_drift = self.get_distance(loc1, loc2)
        if position_drift > 5.0 :
            raise NotAchievedException("position drift high, want < 5.0 m got %f m" % (position_drift))

    def Weathervane(self):
        '''test nose-into-wind functionality'''
        # We test nose into wind code paths and yaw direction in copter autotest,
        # so we shall test the side into wind yaw direction and plane code paths here.
        self.set_parameters({"SIM_WIND_SPD": 10,
                             "SIM_WIND_DIR": 240,
                             "Q_WVANE_ENABLE": 3, # WVANE_ENABLE = 3 gives direction of side into wind
                             "Q_WVANE_GAIN": 3,
                             "STICK_MIXING": 0})

        self.takeoff(10, mode="QLOITER")

        # Turn aircraft to heading 90 deg
        self.set_rc(4, 1700)
        self.wait_heading(90)
        self.set_rc(4, 1500)

        # Now wait for weathervaning to activate and turn side-on to wind at 240 deg therefore heading 150 deg
        self.wait_heading(150, accuracy=5, timeout=180)

        self.do_RTL()

    def CPUFailsafe(self):
        '''In lockup Plane should copy RC inputs to RC outputs'''
        self.plane_CPUFailsafe()

    def QAssist(self):
        '''QuadPlane Assist tests'''
        self.takeoff(50, mode="QHOVER", timeout=120)
        self.set_rc(3, 1800)
        self.change_mode("FBWA")

        # disable stall prevention so roll angle is not limited
        self.set_parameter("STALL_PREVENTION", 0)

        thr_min_pwm = self.get_parameter("Q_M_PWM_MIN")
        lim_roll_deg = self.get_parameter("ROLL_LIMIT_DEG")
        lim_pitch_down_deg = self.get_parameter("PTCH_LIM_MIN_DEG")
        lim_pitch_up_deg = self.get_parameter("PTCH_LIM_MAX_DEG")
        self.progress("Waiting for motors to stop (transition completion)")
        self.wait_servo_channel_value(5,
                                      thr_min_pwm,
                                      timeout=30,
                                      comparator=operator.eq)
        self.delay_sim_time(5, reason="motors to stop after transition")
        self.wait_servo_channel_value(5,
                                      thr_min_pwm,
                                      timeout=30,
                                      comparator=operator.eq)
        self.progress("Stopping forward motor to kill airspeed below limit")
        self.set_rc(3, 1000)
        self.progress("Waiting for qassist to kick in")
        self.wait_servo_channel_value(5, 1400, timeout=30, comparator=operator.gt)
        self.progress("Move forward again, check qassist stops")
        self.set_rc(3, 1800)
        self.progress("Checking qassist stops")
        self.wait_servo_channel_value(5,
                                      thr_min_pwm,
                                      timeout=30,
                                      comparator=operator.eq)
        self.set_rc(3, 1300)

        # Disable speed assist and alt assist during angle assist tests
        self.set_parameters({
            "Q_ASSIST_SPEED": 1,
            "Q_ASSIST_ALT": 0,
        })

        self.start_subtest("Test angle assist (roll)")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.progress("Rolling over to %.0f degrees" % -lim_roll_deg)
        self.set_rc(1, 1000)
        self.wait_roll(-lim_roll_deg, 5)
        self.progress("Killing aileron servo output to force qassist to help")
        self.set_parameter("SERVO1_MIN", 1480)
        self.set_parameter("SERVO1_MAX", 1480)
        self.set_parameter("SERVO1_TRIM", 1480)
        self.progress("Trying to roll over hard the other way")
        self.set_rc(1, 2000)
        self.progress("Waiting for qassist (angle) to kick in")
        self.wait_servo_channel_value(5, 1100, timeout=30, comparator=operator.gt)
        self.wait_statustext('Angle assist', check_context=True)
        self.wait_roll(lim_roll_deg, 5)
        self.context_pop()
        self.set_rc(1, 1500)
        self.progress("Checking qassist stops")
        # we must push RC3 here or the translational drag from the
        # motors keeps our airspeed below AIRSPEED_MIN, and the
        # transition back to pure fixed-wing never completes
        self.set_rc(3, 1800)
        self.wait_servo_channel_value(
            5,
            thr_min_pwm,
            timeout=60,
            comparator=operator.eq,
        )
        self.set_rc(3, 1300)

        self.start_subtest("Test angle assist (pitch-down)")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.progress("Pitching down to %.0f degrees" % lim_pitch_down_deg)
        self.set_rc(2, 1000)
        self.wait_pitch(lim_pitch_down_deg, accuracy=5)
        self.progress("Killing elevator servo output to force qassist to help")
        self.set_parameters({
            "SERVO2_MIN": 1480,
            "SERVO2_MAX": 1480,
            "SERVO2_TRIM": 1480,
        })
        self.progress("Trying to pitch up hard")
        self.set_rc(2, 2000)
        self.progress("Waiting for qassist (angle) to kick in")
        self.wait_servo_channel_value(5, 1100, timeout=30, comparator=operator.gt)
        self.wait_statustext('Angle assist', check_context=True)
        self.set_rc(2, 1500)
        self.wait_pitch(0, accuracy=5)
        self.context_pop()
        self.progress("Checking qassist stops")
        # we must push RC3 here or the translational drag from the
        # motors keeps our airspeed below AIRSPEED_MIN, and the
        # transition back to pure fixed-wing never completes
        self.set_rc(3, 1800)
        self.wait_servo_channel_value(
            5,
            thr_min_pwm,
            timeout=30,
            comparator=operator.eq,
        )
        self.set_rc(3, 1300)

        self.start_subtest("Test angle assist (pitch-up)")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.progress("Pitching up to %.0f degrees" % lim_pitch_up_deg)
        self.set_rc(3, 2000)
        self.delay_sim_time(5, reason="pitch angle to build")
        self.change_mode('MANUAL')
        self.context_push()
        self.context_set_speedup(1)
        self.set_rc(2, 1600)
        self.wait_pitch(lim_pitch_up_deg+5, accuracy=5)
        self.context_pop()
        self.progress("Killing elevator servo output to force qassist to help")
        servo2_out = self.get_servo_channel_value(2)
        self.set_parameters({
            "SERVO2_MIN": servo2_out,
            "SERVO2_MAX": servo2_out,
            "SERVO2_TRIM": servo2_out,
        })
        self.change_mode('FBWA')
        self.progress("Trying to pitch down hard")
        self.set_rc(2, 1000)
        self.progress("Waiting for qassist (angle) to kick in")
        self.wait_servo_channel_value(5, 1100, timeout=30, comparator=operator.gt)
        self.wait_statustext('Angle assist', check_context=True)
        self.set_rc(2, 1500)
        self.wait_pitch(0, accuracy=5)
        self.context_pop()
        self.progress("Checking qassist stops")
        # we must push RC3 here or the translational drag from the
        # motors keeps our airspeed below AIRSPEED_MIN, and the
        # transition back to pure fixed-wing never completes
        self.set_rc(3, 1800)
        self.wait_servo_channel_value(
            5,
            thr_min_pwm,
            timeout=30,
            comparator=operator.eq,
        )
        self.set_rc(3, 1300)

        # Test alt assist, climb to 60m and set assist alt to 50m
        self.context_push()
        guided_loc = self.home_position_as_location()
        guided_loc.set_alt_m(60, AltFrame.ABOVE_HOME)
        self.change_mode("GUIDED")
        self.send_do_reposition(guided_loc)
        self.wait_altitude(58, 62, relative=True, timeout=120)
        self.set_parameter("Q_ASSIST_ALT", 50)

        # Try and descent to 40m
        guided_loc.set_alt_m(40, AltFrame.ABOVE_HOME)
        self.send_do_reposition(guided_loc)

        # Expect alt assist to kick in, eg "Alt assist 48.9m"
        self.wait_statustext(r"Alt assist \d*.\d*m", regex=True, timeout=100)

        # Test transition timeout, should switch to QRTL
        self.set_parameter("Q_TRANS_FAIL_ACT", 1)
        self.set_parameter("Q_TRANS_FAIL", 10)
        self.wait_mode("QRTL")

        self.context_pop()

        self.wait_disarmed(timeout=200)

    def LoiterAltQLand(self):
        '''test loitering and qland with terrain involved'''
        self.LoiterAltQLand_Terrain(
            home="LakeGeorgeLookout",
            ofs_n=0,
            ofs_e=300,
        )
#        self.LoiterAltQLand_Terrain(
#            home="KalaupapaCliffs",
#            ofs_n=500,
#            ofs_e=500,
#        )
        self.LoiterAltQLand_Relative()

    def LoiterAltQLand_Relative(self):
        '''test failsafe where vehicle loiters in fixed-wing mode to a
        specific altitude then changes mode to QLAND'''
        self.set_parameters({
            'BATT_MONITOR': 4,  # LoiterAltQLand
            'BATT_FS_LOW_ACT': 6,  # LoiterAltQLand
        })
        self.reboot_sitl()
        takeoff_alt = 5
        self.takeoff(takeoff_alt, mode='QLOITER')
        loc = self.get_location()
        self.location_offset_ne(loc, 500, 500)
        new_alt = 100
        initial_altitude = self.get_altitude(relative=False, timeout=2)
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            0,
            1,  # reposition flags; 1 means "change to guided"
            0,
            0,
            int(loc.lat * 1e7),
            int(loc.lng * 1e7),
            new_alt,    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        )
        self.wait_altitude(
            new_alt-1,
            new_alt+1,
            timeout=60,
            relative=True,
            minimum_duration=10)
        self.wait_location(loc, timeout=120, accuracy=100, height_accuracy=None)
        self.progress("Triggering failsafe")
        self.set_parameter('BATT_LOW_VOLT', 50)
        self.wait_mode("LOITERALTQLAND")
        self.drain_mav()
        m = self.assert_receive_message('POSITION_TARGET_GLOBAL_INT', very_verbose=True)
        q_rtl_alt = self.get_parameter('Q_RTL_ALT')
        expected_alt = initial_altitude - takeoff_alt + q_rtl_alt

        if abs(m.alt - expected_alt) > 20:
            raise NotAchievedException("Unexpected altitude; expected=%f got=%f" %
                                       (expected_alt, m.alt))
        self.assert_mode('LOITERALTQLAND')
        self.wait_mode('QLAND')
        alt = self.get_altitude(relative=True)
        if abs(alt - q_rtl_alt) > 2:
            raise NotAchievedException("qland too late; want=%f got=%f" %
                                       (alt, q_rtl_alt))

        self.wait_disarmed(timeout=300)

    def LoiterAltQLandLoiterAltControl(self):
        '''check LoiterAltQLand still descends to Q_RTL_ALT before QLAND
        when FLIGHT_OPTIONS has the loiter altitude control bit set'''
        self.set_parameter('FLIGHT_OPTIONS', 1 << 12)  # ENABLE_LOITER_ALT_CONTROL
        self.LoiterAltQLand_Relative()

    def LoiterAltQLand_Terrain(self,
                               home=None,
                               ofs_n=None,
                               ofs_e=None,
                               reposition_alt=100):
        '''test failsafe where vehicle loiters in fixed-wing mode to a
        specific altitude then changes mode to QLAND'''
        self.context_push()
        self.install_terrain_handlers_context()
        self.set_parameters({
            'BATT_MONITOR': 4,  # LoiterAltQLand
            'BATT_FS_LOW_ACT': 6,  # LoiterAltQLand
            'TERRAIN_FOLLOW': 1,  # enabled in all modes
        })
        self.customise_SITL_commandline(
            ["--home", home]
        )
        takeoff_alt = 5
        self.takeoff(takeoff_alt, mode='QLOITER')
        loc = self.get_location()
        self.location_offset_ne(loc, ofs_n, ofs_e)
        initial_altitude = self.get_altitude(relative=False, timeout=2)
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            0,
            1,  # reposition flags; 1 means "change to guided"
            0,
            0,
            int(loc.lat * 1e7),
            int(loc.lng * 1e7),
            reposition_alt,    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        )
        self.wait_altitude(
            reposition_alt-1,
            reposition_alt+1,
            timeout=60,
            relative=True,
            minimum_duration=10)

        self.wait_location(loc, timeout=500, accuracy=100, height_accuracy=None)

        self.progress("Triggering failsafe")
        self.set_parameter('BATT_LOW_VOLT', 50)
        self.wait_mode("LOITERALTQLAND")
        terrain_alt = self.get_terrain_height(verbose=True)
        self.drain_mav()
        m = self.assert_receive_message('POSITION_TARGET_GLOBAL_INT', very_verbose=True)
        q_rtl_alt = self.get_parameter('Q_RTL_ALT')
        expected_alt = terrain_alt + q_rtl_alt

        if abs(m.alt - expected_alt) > 20:
            raise NotAchievedException("Unexpected altitude; expected=%f got=%f" %
                                       (expected_alt, m.alt))
        self.assert_mode('LOITERALTQLAND')
        self.wait_mode('QLAND')
        alt = initial_altitude + self.get_altitude(relative=True)
        if abs(alt - expected_alt) > 10:
            raise NotAchievedException("qland too late; want=%f got=%f" %
                                       (expected_alt, alt))

        self.wait_disarmed(timeout=300)
        self.zero_throttle()
        self.reset_SITL_commandline()
        self.context_pop()

    def GUIDEDToAUTO(self):
        '''Test using GUIDED mode for takeoff before shifting to auto'''
        self.install_terrain_handlers_context()  # mission.txt uses terrain-frame

        self.load_mission("mission.txt")
        self.takeoff(30, mode='GUIDED')

        # extra checks would go here
        self.assert_not_receiving_message('CAMERA_FEEDBACK')

        self.change_mode('AUTO')
        self.wait_current_waypoint(3)
        self.change_mode('QRTL')
        self.wait_disarmed(timeout=240)

    def Tailsitter(self):
        '''tailsitter test'''
        self.set_parameter('Q_FRAME_CLASS', 10)
        self.set_parameter('Q_ENABLE', 1)
        self.set_parameter('Q_TAILSIT_ENABLE', 1)

        self.reboot_sitl()
        self.wait_ready_to_arm()
        value_before = self.get_servo_channel_value(3)
        self.progress("Before: %u" % value_before)
        self.change_mode('QHOVER')
        tstart = self.get_sim_time()
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > 60:
                break
            value_after = self.get_servo_channel_value(3)
            self.progress("After: t=%f output=%u" % ((now - tstart), value_after))
            if value_before != value_after:
                raise NotAchievedException("Changed throttle output on mode change to QHOVER")
        self.disarm_vehicle()

    def TailsitterTransition(self):
        '''simple transition for tailsitter'''
        self.customise_SITL_commandline(
            [],
            defaults_filepath=self.model_defaults_filepath('plane-tailsitter'),
            model="plane-tailsitter",
            wipe=True,
        )
        self.reboot_sitl()

        self.fly_simple_transition('Transition FW done')

        self.assert_transition_state_logging((10, 11, 12), [10, 12, 11, 10])

    def assert_transition_state_logging(self, allowed_states, expected_states):
        '''check that QTUN.Trn in the current onboard log only took values
        from allowed_states and passed through expected_states in order'''
        dfreader = self.dfreader_for_current_onboard_log()
        states = []
        while True:
            m = dfreader.recv_match(type='QTUN')
            if m is None:
                break
            if len(states) == 0 or states[-1] != m.Trn:
                states.append(m.Trn)
        self.progress(f"QTUN.Trn sequence: {states}")
        if any(s not in allowed_states for s in states):
            raise NotAchievedException(f"QTUN.Trn {states} not all in {allowed_states}")
        remaining = iter(states)
        if not all(s in remaining for s in expected_states):
            raise NotAchievedException(f"QTUN.Trn {states} does not pass through {expected_states}")

    def fly_simple_transition(self, transition_done_text):
        '''take off in VTOL, transition to fixed-wing, fly for a while
        and return in QRTL, failing on any ground strike before the
        final landing descent and on a hard one at any time'''
        self.context_push()
        self.install_message_hook_context(vehicle_test_suite.TestSuite.FailFastHardGroundStrike(self, 5))
        self.takeoff(30, mode='GUIDED')
        self.context_push()
        self.install_message_hook_context(vehicle_test_suite.TestSuite.FailFastStatusText(self, "SIM Hit ground"))
        self.context_collect('STATUSTEXT')
        self.set_rc(3, 2000)
        self.change_mode('FBWA')
        self.wait_statustext(transition_done_text, check_context=True, timeout=120)
        self.delay_sim_time(10, reason="fly fixed-wing")
        self.change_mode('QRTL')
        self.wait_statustext('Land final started', check_context=True, timeout=300)
        self.context_pop()
        self.wait_disarmed(timeout=300)
        self.context_pop()

    def SLTTransition(self):
        '''simple transition for separate lift thrust quadplane'''
        self.fly_simple_transition('Transition done')

        self.assert_transition_state_logging((0, 1, 2), [0, 1, 2])

    def CopterTailsitterTransition(self):
        '''simple transition for copter tailsitter'''
        self.customise_SITL_commandline(
            [],
            defaults_filepath=self.model_defaults_filepath('quadplane-copter_tailsitter'),
            model="quadplane-copter_tailsitter",
            wipe=True,
        )
        self.reboot_sitl()

        self.fly_simple_transition('Transition FW done')

        self.assert_transition_state_logging((10, 11, 12), [10, 12, 11, 10])

    def CopterTailsitter(self):
        '''copter tailsitter test'''
        self.customise_SITL_commandline(
            [],
            model="quadplane-copter_tailsitter",
            wipe=True,
        )

        self.reboot_sitl()
        servo_under_test = 7  # We want to examine servo 7, assuming it's NOT covered by Q_TAILSIT_MOTMX.
        servo_string = f"SERVO{servo_under_test}_FUNCTION"
        self.progress('Assert that the servo is a quad motor')
        assert self.get_parameter(servo_string) >= 33 and self.get_parameter(servo_string) <= 36
        min_pwm = self.get_parameter("Q_M_PWM_MIN")

        self.wait_ready_to_arm()
        self.takeoff(60, mode='GUIDED')
        self.progress("Starting LOITER")
        self.change_mode("LOITER")
        self.context_collect("STATUSTEXT")
        # Wait for the transition to be done and no longer assisting.  A
        # settle-then-check is used here rather than polling for the servo
        # value: the VTOL motor output passes transiently through min_pwm
        # while it is still assisting.
        self.delay_sim_time(20, reason="transition to complete")
        servo_pwm = self.get_servo_channel_value(servo_under_test)
        if servo_pwm != min_pwm:
            raise NotAchievedException(f"The VTOL motor did not stop: {servo_pwm} != {min_pwm}")
        self.context_clear_collection("STATUSTEXT")
        self.progress("Starting QLAND")
        self.change_mode("QLAND")
        self.wait_statustext("Rangefinder engaged", check_context=True, timeout=60)
        self.wait_disarmed(timeout=100)

    def setup_ICEngine_vehicle(self):
        '''restarts SITL with an IC Engine setup'''
        model = "quadplane-ice"
        self.customise_SITL_commandline(
            [],
            model=model,
            wipe=False,
        )

    def ICEngine(self):
        '''Test ICE Engine support'''
        rc_engine_start_chan = 11
        self.setup_ICEngine_vehicle()

        self.wait_ready_to_arm()
        self.wait_rpm(1, 0, 0, minimum_duration=1)
        self.arm_vehicle()
        self.wait_rpm(1, 0, 0, minimum_duration=1)
        self.context_collect("STATUSTEXT")
        self.progress("Setting engine-start RC switch to HIGH")
        self.set_rc(rc_engine_start_chan, 2000)
        self.wait_statustext("Starting engine", check_context=True)
        self.wait_rpm(1, 300, 400, minimum_duration=1)
        self.progress("Setting engine-start RC switch to MID")
        self.set_rc(rc_engine_start_chan, 1500)
        self.progress("Setting full throttle")
        self.set_rc(3, 2000)
        self.wait_rpm(1, 6500, 7500, minimum_duration=30, timeout=40)
        self.progress("Setting min-throttle")
        self.set_rc(3, 1000)
        self.wait_rpm(1, 65, 75, minimum_duration=1)
        self.progress("Setting engine-start RC switch to LOW")
        self.set_rc(rc_engine_start_chan, 1000)
        self.wait_rpm(1, 0, 0, minimum_duration=1)
        # ICE provides forward thrust, which can make us think we're flying:
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

        self.start_subtest("Testing throttle out in manual mode")
        self.change_mode('MANUAL')
        self.set_rc(3, 1700)
        self.wait_servo_channel_value(3, 2000)
        self.set_parameter("ICE_OPTIONS", 4)
        # remember that throttle is reversed!
        self.wait_servo_channel_value(3, 1300)
        self.change_mode('FBWA')
        self.wait_servo_channel_value(3, 2000)

        self.start_subtest("Testing automatic restart")
        # Limit start attempts to 4
        max_tries = 4
        self.set_parameter("ICE_STRT_MX_RTRY", max_tries)
        # Make the engine unable to run (by messing up the RPM sensor)
        rpm_chan = self.get_parameter("ICE_RPM_CHAN")
        self.set_parameter("ICE_RPM_CHAN", 120) # Set to a non-existent sensor
        self.set_rc(rc_engine_start_chan, 2000)
        self.wait_statustext("Uncommanded engine stop")
        self.wait_statustext("Starting engine")
        # Restore the engine
        self.set_parameter("ICE_RPM_CHAN", rpm_chan)
        # Make sure the engine continues to run for the next 30 seconds
        try:
            self.wait_statustext("Uncommanded engine stop", timeout=30)
            # The desired result is for the wait_statustext raise AutoTestTimeoutException
            raise NotAchievedException("Engine stopped unexpectedly")
        except AutoTestTimeoutException:
            pass
        self.context_stop_collecting("STATUSTEXT")

        self.start_subtest("Testing automatic starter attempt limit")
        # Try this test twice.
        # For the first run, since the engine has been running successfully in
        # the previous test for 30 seconds, the limit should reset. For the
        # second run, after commanding an engine stop, the limit should reset.
        for i in range(2):
            self.context_collect("STATUSTEXT")
            self.set_parameter("ICE_RPM_CHAN", 120) # Set to a non-existent sensor
            self.set_rc(rc_engine_start_chan, 2000)
            self.wait_statustext("Engine max crank attempts reached", check_context=True, timeout=30)
            # wait for another 30 seconds to make sure the engine doesn't restart
            self.delay_sim_time(30, reason="engine restart check")
            messages = self.context_get().collections["STATUSTEXT"]
            self.context_stop_collecting("STATUSTEXT")
            # check for the exact number of starter attempts
            attempts = 0
            for m in messages:
                if "Starting engine" == m.text:
                    attempts += 1
            if attempts != max_tries:
                raise NotAchievedException(f"Run {i+1}: Expected {max_tries} attempts, got {attempts}")
            # Command an engine stop
            self.context_collect("STATUSTEXT")
            self.set_rc(rc_engine_start_chan, 1000)
            self.wait_statustext("ignition:0", check_context=True)
            self.context_stop_collecting("STATUSTEXT")

    def ICEngineMission(self):
        '''Test ICE Engine Mission support'''
        rc_engine_start_chan = 11
        self.setup_ICEngine_vehicle()

        self.load_mission("mission.txt")
        self.wait_ready_to_arm()
        self.set_rc(rc_engine_start_chan, 2000)
        self.arm_vehicle()
        self.change_mode('AUTO')
        self.wait_disarmed(timeout=300)

    def ICEngineRPMGovernor(self):
        '''Test ICE idle and redline governor'''
        self.setup_ICEngine_vehicle()

        # allow running while disarmed
        options = int(self.get_parameter("ICE_OPTIONS"))
        options |= 1 << 2
        self.set_parameter("ICE_OPTIONS", options)

        self.start_subtest("ICEngine idle governor")
        # idle governor should work even in non-manual mode
        self.change_mode('QHOVER')
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_ENGINE_CONTROL, p1=1)

        deadband = 50
        self.set_parameter("ICE_IDLE_DB", deadband)
        # Test two RPM settings to make sure we don't pass as a fluke
        for idle_rpm in (1000, 1500):
            self.set_parameter("ICE_IDLE_RPM", idle_rpm)
            self.wait_rpm(
                1,
                idle_rpm - 1.1 * deadband,
                idle_rpm + 1.1 * deadband,
                timeout=60,
                minimum_duration=15,
            )

        self.start_subtest("ICEngine redline governor")
        self.change_mode('MANUAL')
        # The redline governor only works properly while armed
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(3, 2000)
        for redline_rpm in (6500, 6000):
            self.set_parameter("ICE_REDLINE_RPM", redline_rpm)
            self.wait_rpm(
                1,
                redline_rpm - 2 * deadband,
                redline_rpm,
                timeout=60,
                minimum_duration=15,
            )
        self.set_rc(3, 1000)
        self.disarm_vehicle()

    def MAV_CMD_DO_ENGINE_CONTROL(self):
        '''test MAV_CMD_DO_ENGINE_CONTROL mavlink command'''

        expected_idle_rpm_min = 65
        expected_idle_rpm_max = 75
        expected_starter_rpm_min = 345
        expected_starter_rpm_max = 355

        rc_engine_start_chan = 11
        self.setup_ICEngine_vehicle()

        self.wait_ready_to_arm()

        for method in self.run_cmd, self.run_cmd_int:
            self.change_mode('MANUAL')
            self.set_rc(rc_engine_start_chan, 1500)  # allow motor to run
            self.wait_rpm(1, 0, 0, minimum_duration=1)
            self.arm_vehicle()
            self.wait_rpm(1, 0, 0, minimum_duration=1)
            self.start_subtest("Start motor")
            method(mavutil.mavlink.MAV_CMD_DO_ENGINE_CONTROL, p1=1)
            self.wait_rpm(1, expected_starter_rpm_min, expected_starter_rpm_max)
            self.wait_rpm(1, expected_idle_rpm_min, expected_idle_rpm_max, minimum_duration=10)

            # starting the motor while it is running is failure
            # (probably wrong, but that's how this works):
            self.start_subtest("try start motor again")
            self.context_collect('STATUSTEXT')
            method(mavutil.mavlink.MAV_CMD_DO_ENGINE_CONTROL, p1=1, want_result=mavutil.mavlink.MAV_RESULT_FAILED)
            self.wait_statustext("already running", check_context=True)
            self.context_stop_collecting('STATUSTEXT')
            # shouldn't affect run state:
            self.wait_rpm(1, expected_idle_rpm_min, expected_idle_rpm_max, minimum_duration=1)

            self.start_subtest("Stop motor")
            method(mavutil.mavlink.MAV_CMD_DO_ENGINE_CONTROL, p1=0)
            self.wait_rpm(1, 0, 0, minimum_duration=1)

            self.start_subtest("Stop motor (again)")
            method(mavutil.mavlink.MAV_CMD_DO_ENGINE_CONTROL, p1=0)
            self.wait_rpm(1, 0, 0, minimum_duration=1)

            self.start_subtest("Check start chan control disable")
            old_start_channel_value = self.get_rc_channel_value(rc_engine_start_chan)
            self.set_rc(rc_engine_start_chan, 1000)
            self.wait_rc_channel_value(rc_engine_start_chan, 1000, timeout=5)
            self.context_collect('STATUSTEXT')
            method(mavutil.mavlink.MAV_CMD_DO_ENGINE_CONTROL, p1=1, want_result=mavutil.mavlink.MAV_RESULT_FAILED)
            self.wait_statustext("start control disabled", check_context=True)
            self.context_stop_collecting('STATUSTEXT')
            self.set_rc(rc_engine_start_chan, old_start_channel_value)
            self.wait_rpm(1, 0, 0, minimum_duration=1)

            self.start_subtest("test start-at-height")
            self.wait_rpm(1, 0, 0, minimum_duration=1)
            self.context_collect('STATUSTEXT')
            method(
                mavutil.mavlink.MAV_CMD_DO_ENGINE_CONTROL,
                p1=1,  # start
                p3=15.5, # ... at 15.5 metres
            )
            self.wait_statustext("height set to 15.5m", check_context=True)
            self.wait_rpm(1, 0, 0, minimum_duration=2)

            self.takeoff(20, mode='GUIDED')
            self.wait_rpm(1, expected_starter_rpm_min, expected_starter_rpm_max, minimum_duration=1)
            self.wait_statustext("Engine running", check_context=True)
            self.context_stop_collecting('STATUSTEXT')

            # stop the motor again:
            method(mavutil.mavlink.MAV_CMD_DO_ENGINE_CONTROL, p1=0)
            self.wait_rpm(1, 0, 0, minimum_duration=1)

            self.change_mode('QLAND')
            self.wait_disarmed(timeout=45)

    def Ship(self):
        '''Ensure we can take off from simulated ship'''
        self.context_push()
        self.set_parameters({
            'SIM_SHIP_ENABLE': 1,
            'SIM_SHIP_SPEED': 1,  # the default of 3 will break this test
        })
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(3, 1700)
        # self.delay_sim_time(1, "let data in log accrue")
        # self.send_debug_trap()
        # output here is a bit weird as we also receive altitude from
        # the simulated ship....
        self.wait_altitude(20, 30, relative=True)
        self.disarm_vehicle(force=True)
        self.context_pop()
        self.reboot_sitl()

    def MidAirDisarmDisallowed(self):
        '''Check disarm behaviour in Q-mode'''
        self.start_subtest("Basic arm in qloiter")
        self.set_parameter("FLIGHT_OPTIONS", 0)
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.disarm_vehicle()

        self.context_push()
        self.start_subtest("Ensure disarming in q-modes on ground works")
        self.set_parameter("FLIGHT_OPTIONS", 1 << 11)
        self.arm_vehicle()
        self.disarm_vehicle()  # should be OK as we're not flying yet
        self.context_pop()

        self.start_subtest("Ensure no disarming mid-air")
        self.arm_vehicle()
        self.set_rc(3, 2000)
        self.wait_altitude(5, 50, relative=True)
        self.set_rc(3, 1000)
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

        self.change_mode('QLAND')
        self.wait_disarmed()

        self.start_subtest("Check we can disarm after a short period on the ground")
        self.takeoff(5, 'QHOVER')
        self.change_mode('QLAND')
        try:
            self.set_message_rate_hz(mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 10)
            self.wait_extended_sys_state(
                landed_state=mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND,
                vtol_state=mavutil.mavlink.MAV_VTOL_STATE_MC,
                timeout=60
            )
        except Exception:
            self.set_message_rate_hz(mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 0)
            raise

        self.set_message_rate_hz(mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, -1)
        self.disarm_vehicle()

    def MAV_CMD_NAV_LOITER_TO_ALT(self, target_system=1, target_component=1):
        '''ensure consecutive loiter to alts work'''
        self.start_flying_mission('mission.txt')
        self.wait_current_waypoint(4, timeout=240)
        self.assert_altitude(120, accuracy=5, relative=True)
        self.delay_sim_time(30, reason="altitude to remain stable")
        self.assert_altitude(120, accuracy=5, relative=True)
        self.set_current_waypoint(5)
        self.wait_altitude(altitude_min=65, altitude_max=75, relative=True)
        if self.current_waypoint() != 5:
            raise NotAchievedException("Should pass 90m before passing waypoint 5")
        self.wait_disarmed(timeout=300)

    def WPSpdChange(self):
        '''verify Q_WP_SPD takes effect on AUTO entry without reboot'''
        # enable VTOL-only AUTO so Q_WP_SPD controls cruise speed
        self.set_parameter('Q_ENABLE', 2)
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 700, 0, 40),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, -700, 0, 40),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 700, 0, 40),
        ])

        # set Q_WP_SPD above default (5) without rebooting after the change
        self.set_parameter('Q_WP_SPD', 12.0)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode('AUTO')

        # wait for VTOL takeoff to complete, then check cruise speed
        self.wait_altitude(35, 45, relative=True, timeout=60)
        self.wait_groundspeed(8, 16, timeout=60)

        # switch to QRTL so the plane ends up where it started
        self.change_mode('QRTL')
        self.wait_disarmed(timeout=120)

    def Mission(self):
        '''fly the OBC 2016 mission in Dalby'''
        self.load_mission("Dalby-OBC2016.txt")
        self.load_fence("Dalby-OBC2016-fence.txt")
        if self.mavproxy is not None:
            self.mavproxy.send('wp list\n')
        self.install_terrain_handlers_context()
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode('AUTO')
        self.wait_waypoint(1, 19, max_dist_to_final_wp_m=60, timeout=1200)

        self.wait_disarmed(timeout=120) # give quadplane a long time to land
        # wait for blood sample here
        self.set_current_waypoint(20)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_waypoint(20, 34, max_dist_to_final_wp_m=60, timeout=1200)

        self.wait_disarmed(timeout=120) # give quadplane a long time to land
        self.progress("Mission OK")

    def VTOLLandSpiral(self):
        '''check spiral-to-alt option for landing'''
        self.fly_mission('mission.txt')
        self.set_parameter('WP_LOITER_RAD', -self.get_parameter('WP_LOITER_RAD'))
        self.set_current_waypoint(0, check_afterwards=False)
        self.fly_mission('mission.txt')

    # The gains quicktune saves when it finishes.  Written by the applet
    # or the C++ implementation rather than by us, so the suite cannot
    # revert them and they would persist for the rest of the session.
    # everything quicktune can save; the axes and suffixes here are
    # AP_Quicktune::Param (libraries/AP_Quicktune/AP_Quicktune.h)
    quicktune_saved_gains = [
        "Q_A_RAT_%s_%s" % (axis, suffix)
        for axis in ("RLL", "PIT", "YAW")
        for suffix in ("P", "I", "D", "SMAX", "FLTT", "FLTD", "FLTE", "FF")
    ]

    def VTOLQuicktune(self):
        '''VTOL Quicktune'''
        self.context_preserve_parameters(self.quicktune_saved_gains)
        self.install_applet_script_context("VTOL-quicktune.lua")

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SIM_SPEEDUP": 20, # need to give some cycles to lua
            "RC7_OPTION": 300,
        })

        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "QUIK_ENABLE" : 1,
            "QUIK_DOUBLE_TIME" : 5, # run faster for autotest
            })

        self.scripting_restart()
        self.wait_text("Quicktune for quadplane loaded", check_context=True)

        self.wait_ready_to_arm()
        self.change_mode("QLOITER")
        self.arm_vehicle()
        self.takeoff(20, 'QLOITER')

        # use rc switch to start tune
        self.set_rc(7, 1500)

        self.wait_text("Tuning: starting tune", check_context=True)
        for axis in ['RLL', 'PIT', 'YAW']:
            self.wait_text("Starting %s tune" % axis, check_context=True)
            self.wait_text("Tuning: %s_D done" % axis, check_context=True, timeout=120)
            self.wait_text("Tuning: %s_P done" % axis, check_context=True, timeout=120)
            self.wait_text("Tuning: %s done" % axis, check_context=True, timeout=120)
        self.wait_text("Tuning: YAW done", check_context=True, timeout=120)

        # to test aux function method, use aux fn for save
        self.run_auxfunc(300, 2)
        self.wait_text("Tuning: saved", check_context=True)
        # and put the switch back: aux function state survives
        # context_pop(), and this test does not reboot afterwards
        self.run_auxfunc(300, 0)
        self.change_mode("QLAND")

        self.wait_disarmed(timeout=120)

    def VTOLQuicktune_CPP(self):
        '''VTOL Quicktune in C++'''
        self.context_preserve_parameters(self.quicktune_saved_gains)
        self.set_parameters({
            "RC7_OPTION": 181,
            "QWIK_ENABLE" : 1,
            "QWIK_DOUBLE_TIME" : 5, # run faster for autotest
        })

        self.context_push()
        self.context_collect('STATUSTEXT')

        # reduce roll/pitch gains by 2
        gain_mul = 0.5
        soften_params = ['Q_A_RAT_RLL_P', 'Q_A_RAT_RLL_I', 'Q_A_RAT_RLL_D',
                         'Q_A_RAT_PIT_P', 'Q_A_RAT_PIT_I', 'Q_A_RAT_PIT_D',
                         'Q_A_RAT_YAW_P', 'Q_A_RAT_YAW_I']

        original_values = self.get_parameters(soften_params)

        softened_values = {}
        for p in original_values.keys():
            softened_values[p] = original_values[p] * gain_mul
        self.set_parameters(softened_values)

        self.wait_ready_to_arm()
        self.change_mode("QLOITER")
        self.set_rc(7, 1000)
        self.arm_vehicle()
        self.takeoff(20, 'QLOITER')

        # use rc switch to start tune
        self.set_rc(7, 1500)

        self.wait_text("Quicktune: starting tune", check_context=True)
        for axis in ['Roll', 'Pitch', 'Yaw']:
            self.wait_text("Starting %s tune" % axis, check_context=True)
            self.wait_text("Quicktune: %s D done" % axis, check_context=True, timeout=120)
            self.wait_text("Quicktune: %s P done" % axis, check_context=True, timeout=120)
            self.wait_text("Quicktune: %s done" % axis, check_context=True, timeout=120)

        new_values = self.get_parameters(soften_params)
        for p in original_values.keys():
            threshold = 0.8 * original_values[p]
            self.progress("tuned param %s %.4f need %.4f" % (p, new_values[p], threshold))
            if new_values[p] < threshold:
                raise NotAchievedException(
                    "parameter %s %.4f not increased over %.4f" %
                    (p, new_values[p], threshold))

        self.progress("ensure we are not overtuned")
        self.set_parameters({
            'SIM_ENGINE_MUL': 0.9,
            'SIM_ENGINE_FAIL': 1 << 0,
        })

        self.delay_sim_time(5, reason="engine failure effect")

        # and restore it
        self.set_parameter('SIM_ENGINE_MUL', 1)

        for i in range(5):
            self.wait_heartbeat()

        if self.statustext_in_collections("ABORTING"):
            raise NotAchievedException("tune has aborted, overtuned")

        self.progress("using aux fn for save tune")

        # to test aux function method, use aux fn for save
        self.run_auxfunc(181, 2)
        self.wait_text("Quicktune: saved", check_context=True)
        self.change_mode("QLAND")

        self.wait_disarmed(timeout=120)
        self.set_parameter("QWIK_ENABLE", 0)
        self.context_pop()
        self.reboot_sitl()

    def PrecisionLanding(self):
        '''VTOL precision landing'''

        self.install_applet_script_context("plane_precland.lua")

        self.set_parameters({
            "SCR_ENABLE": 1,
            "PLND_ENABLED": 1,
            "PLND_TYPE": 4,
            "SIM_PLD_ENABLE":   1,
            "SIM_PLD_HEIGHT" : 0,
            "SIM_PLD_ALT_LMT" : 50,
            "SIM_PLD_DIST_LMT" : 30,
            "RNGFND1_TYPE": 100,
            "RNGFND1_PIN" : 0,
            "RNGFND1_SCALING" : 12.2,
            "RNGFND1_MAX" : 50.00,
            "RNGFND_LANDING" : 1,
        })

        self.reboot_sitl()

        self.set_parameters({
            "PLND_ALT_CUTOFF" : 5,
            "SIM_SPEEDUP" : 10,
            })

        self.context_collect('STATUSTEXT')

        self.scripting_restart()
        self.wait_text("PLND: Loaded", check_context=True)

        self.wait_ready_to_arm()

        # place the target near the vehicle's current position - which,
        # having just rebooted, is the spawn position.  Sampling the
        # position before the reboot places the target wherever the
        # previous test happened to leave the vehicle, which can be
        # hundreds of metres from where QRTL will descend:
        here = self.get_location()
        target = self.offset_location_ne(here, 20, 0)
        self.set_parameters({
            "SIM_PLD_LAT": target.lat,
            "SIM_PLD_LON": target.lng,
        })

        self.change_mode("GUIDED")
        self.arm_vehicle()
        self.takeoff(60, 'GUIDED')
        self.wait_altitude(58, 62, relative=True)
        self.drain_mav()
        self.change_mode("QRTL")

        self.wait_text("PLND: Target Acquired", check_context=True, timeout=60)

        self.wait_disarmed(timeout=180)
        loc2 = self.get_location()
        error = self.get_distance(target, loc2)
        self.progress("Target error %.1fm" % error)
        if error > 2:
            raise NotAchievedException("too far from target %.1fm" % error)

    def ShipLanding(self):
        '''ship landing test'''
        self.install_applet_script_context("plane_ship_landing.lua")

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SIM_SHIP_ENABLE": 1,
            "SIM_SHIP_SPEED": 5,
            "Q_WP_SPD": 7.0,
            "Q_P_NE_POS_P": 0.25,
            "Q_P_NE_VEL_D": 0.25,
            "Q_P_NE_VEL_I": 0.25,
            "Q_P_NE_VEL_P": 1.0,
            "SIM_SHIP_DSIZE": 10,
            "FOLL_ENABLE": 1,
            "FOLL_SYSID": 17,
            "FOLL_OFS_TYPE": 1,
            "SIM_TERRAIN" : 0,
            "TERRAIN_ENABLE" : 0,
        })

        self.load_mission("takeoff100.txt")

        self.reboot_sitl(check_position=False)

        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "SHIP_ENABLE" : 1,
            "SIM_SPEEDUP" : 10,
            })

        self.scripting_restart()
        self.wait_text("ShipLanding: loaded", check_context=True)

        self.wait_ready_to_arm()
        self.change_mode("AUTO")
        self.arm_vehicle()
        self.wait_altitude(95, 105, relative=True, timeout=90)
        self.drain_mav()

        self.wait_text("Mission complete, changing mode to RTL", check_context=True, timeout=60)
        self.wait_text("Descending for approach", check_context=True, timeout=60)
        self.wait_text("Reached target altitude", check_context=True, timeout=120)
        self.wait_text("Starting approach", check_context=True, timeout=120)
        self.wait_text("Land complete", check_context=True, timeout=120)

        self.wait_disarmed(timeout=180)

        # we confirm successful landing on the ship from our ground speed. The
        # deck is just 10m in size, so we must be within 10m if we are moving
        # with the deck
        self.wait_groundspeed(4.8, 5.2)

        tstart = self.get_sim_time_cached()
        ship_gpi = None
        vehicle_gpi = None
        while ship_gpi is None or vehicle_gpi is None:
            if self.get_sim_time_cached() - tstart > 5:
                raise NotAchievedException("Did not get GPI for ship")
            gpi = self.assert_receive_message('GLOBAL_POSITION_INT')
            if gpi.get_srcSystem() == 17:
                ship_gpi = gpi
            elif gpi.get_srcSystem() == 1:
                vehicle_gpi = gpi

        distance = self.get_distance_int(vehicle_gpi, ship_gpi)
        self.progress(f"{distance=}")
        max_distance = 1.2
        if distance > max_distance:
            raise NotAchievedException(f"Did not land within {max_distance}m of ship {distance=}")

        # we are not at the home location - reboot so the next test starts there
        self.set_parameter("SIM_SHIP_ENABLE", 0)
        self.reboot_sitl()

    def RCDisableAirspeedUse(self):
        '''check disabling airspeed using RC switch'''
        self.set_parameter("RC9_OPTION", 106)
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

        self.progress("Disabling airspeed sensor")
        self.context_push()
        self.set_rc(9, 2000)
        self.set_parameters({
            "COMPASS_ENABLE": 0,
            "EK2_ENABLE": 0,
            "AHRS_EKF_TYPE": 3,
            "COMPASS_USE": 0,
            "COMPASS_USE2": 0,
            "COMPASS_USE3": 0,
            "ARMING_SKIPCHK": 1 << 2,  # disables compass
        })

        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.wait_prearm_sys_status_healthy(timeout=120)
        self.change_mode('QLOITER')
        self.arm_vehicle()
        self.set_rc(3, 2000)
        self.wait_altitude(10, 30, relative=True)
        self.change_mode('FBWA')
        self.wait_statustext('Transition done')
        # the vehicle stays in DCM until there's velocity - make sure
        # we did go to EK3 evenutally, 'though:
        self.wait_statustext('EKF3 active', check_context=True)

        self.disarm_vehicle(force=True)
        self.context_pop()
        self.reboot_sitl()

    def mission_MAV_CMD_DO_VTOL_TRANSITION(self):
        '''mission item forces transition'''
        wps = self.create_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 200, 0, 30),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION,
                p1=mavutil.mavlink.MAV_VTOL_STATE_MC
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 300, 200, 30),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION,
                p1=mavutil.mavlink.MAV_VTOL_STATE_FW
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 100, 200, 30),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.check_mission_upload_download(wps)

        self.change_mode('AUTO')
        self.wait_ready_to_arm()

        self.arm_vehicle()
        self.wait_current_waypoint(4)
        self.wait_servo_channel_value(5, 1200, comparator=operator.gt)
        self.wait_current_waypoint(6)
        self.wait_servo_channel_value(5, 1000, comparator=operator.eq, timeout=90)

        self.fly_home_land_and_disarm()

    def mavlink_MAV_CMD_DO_VTOL_TRANSITION(self):
        '''mavlink command forces transition during mission'''
        wps = self.create_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.check_mission_upload_download(wps)

        self.change_mode('AUTO')
        self.wait_ready_to_arm()

        self.arm_vehicle()
        self.wait_current_waypoint(2)
        self.wait_servo_channel_value(5, 1000, comparator=operator.eq, timeout=90)

        for command in self.run_cmd, self.run_cmd_int:
            command(mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION, p1=mavutil.mavlink.MAV_VTOL_STATE_MC)
            self.wait_servo_channel_value(5, 1200, comparator=operator.gt, timeout=300)
            command(mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION, p1=mavutil.mavlink.MAV_VTOL_STATE_FW)
            self.wait_servo_channel_value(5, 1000, comparator=operator.eq, timeout=90)

        self.fly_home_land_and_disarm()

    def TransitionMinThrottle(self):
        '''Ensure that TKOFF_THR_MIN is applied during the forward transition'''
        wps = self.create_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.check_mission_upload_download(wps)
        self.set_parameter('TKOFF_THR_MIN', 80)

        self.change_mode('AUTO')
        self.wait_ready_to_arm()

        self.arm_vehicle()
        self.wait_current_waypoint(2)
        # Wait for 5 seconds into the transition.
        self.delay_sim_time(5, reason="transition to progress")
        # Ensure TKOFF_THR_MIN is still respected.
        thr_min = self.get_parameter('TKOFF_THR_MIN')
        self.wait_servo_channel_value(3, 1000+thr_min*10, comparator=operator.eq)

        self.fly_home_land_and_disarm()

    def BackTransitionMinThrottle(self):
        '''Ensure min throttle is applied during back transition.'''
        wps = self.create_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.check_mission_upload_download(wps)
        self.set_parameter('Q_RTL_MODE', 1)

        trim_pwm = 1000 + 10*self.get_parameter("TRIM_THROTTLE")
        min_pwm = 1000 + 10*self.get_parameter("THR_MIN")

        self.change_mode('AUTO')
        self.wait_ready_to_arm()

        self.arm_vehicle()
        self.context_collect('STATUSTEXT')

        self.wait_statustext("VTOL airbrake", check_context=True, timeout=300)
        self.wait_servo_channel_value(3, trim_pwm, comparator=operator.le, timeout=1)

        self.wait_statustext("VTOL position1", check_context=True, timeout=10)
        self.wait_servo_channel_value(3, min_pwm+10, comparator=operator.le, timeout=1)

        self.wait_disarmed(timeout=60)

    def VTOLApproachRadiusHighAltitude(self):
        '''check VTOL approach breakout waits for the altitude scaled loiter radius'''
        # start high enough that the loiter radius is scaled up significantly,
        # the radius actually flown is about 1.2 times that requested at 2000m
        self.customise_SITL_commandline(["--home", "-35.362938,149.165085,2000,0"])

        approach_radius = 450
        wind_dir = 120
        alt = 60
        self.set_parameters({
            "Q_RTL_MODE": 2,
            "Q_FW_LND_APR_RAD": approach_radius,
            "Q_RTL_ALT": alt,
            "RTL_ALTITUDE": alt,
            "WP_LOITER_RAD": 80,
            "SIM_WIND_DIR": wind_dir,
            "SIM_WIND_SPD": 4,
        })

        # loiter over home, well inside the approach radius
        self.takeoff(alt, mode='GUIDED', timeout=100)
        self.change_mode('LOITER')
        self.delay_sim_time(90, reason="learn wind for approach direction")

        # The approach is flown into wind, the vehicle breaks out of the loiter
        # when its heading is 90 degrees before that. Start the RTL such that
        # the vehicle flies out from inside the approach loiter on about the
        # breakout heading, it settles about 20 degrees on from the heading at
        # the mode change. If the unscaled radius were used for the "ensure
        # radius" check the vehicle would breakout as soon as it passed that
        # radius.
        breakout_heading = (wind_dir + 270) % 360
        self.wait_heading((breakout_heading - 25) % 360, timeout=120)

        self.context_collect('STATUSTEXT')
        self.change_mode('RTL')
        self.wait_statustext("Starting VTOL land approach path", check_context=True, timeout=600)
        dist = self.distance_to_home(use_cached_home=True)
        min_dist = approach_radius * 1.15
        self.progress("Breakout at %.1fm from home, want at least %.1fm" % (dist, min_dist))
        if dist < min_dist:
            raise NotAchievedException("Breakout inside altitude scaled loiter radius (%.1fm < %.1fm)" % (dist, min_dist))

        self.wait_disarmed(timeout=300)

    def MAV_CMD_NAV_TAKEOFF(self):
        '''test issuing takeoff command via mavlink'''
        self.change_mode('GUIDED')
        self.wait_ready_to_arm()

        self.arm_vehicle()

        self.start_subtest("NAV_VTOL_TAKEOFF is not a runtime command on Plane")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF,
            p7=5,
            want_result=mavutil.mavlink.MAV_RESULT_UNSUPPORTED,
        )

        self.run_cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=5)
        self.wait_altitude(4.5, 5.5, minimum_duration=5, relative=True)
        self.change_mode('QLAND')
        self.wait_disarmed()

        self.start_subtest("Check NAV_TAKEOFF is above current location, not home location")
        self.change_mode('GUIDED')
        self.wait_ready_to_arm()

        # reset home 20 metres above current location
        current_alt_abs = self.get_altitude(relative=False)

        loc = self.get_location()

        home_z_ofs = 20
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_SET_HOME,
            p5=loc.lat,
            p6=loc.lng,
            p7=current_alt_abs + home_z_ofs,
        )

        self.arm_vehicle()
        takeoff_alt = 5
        self.run_cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=takeoff_alt)
        self.wait_altitude(
            current_alt_abs + takeoff_alt - 0.5,
            current_alt_abs + takeoff_alt + 0.5,
            minimum_duration=5,
            relative=False,
        )
        self.change_mode('QLAND')
        self.wait_disarmed()

        self.reboot_sitl()  # unlock home position

    def Q_GUIDED_MODE(self):
        '''test moving in VTOL mode with SET_POSITION_TARGET_GLOBAL_INT'''
        self.set_parameter('Q_GUIDED_MODE', 1)
        self.change_mode('GUIDED')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.run_cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=15)
        self.wait_altitude(14, 16, relative=True)

        target_alt = 30
        loc = self.offset_location_ne(self.home_position_as_location(), 50, 50)
        loc.set_alt_m(target_alt, AltFrame.ABOVE_HOME)

        # set position target
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            0,
            1,  # reposition flags; 1 means "change to guided"
            0,
            0,
            int(loc.lat * 1e7),
            int(loc.lng * 1e7),
            target_alt,    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        )
        self.wait_location(loc, timeout=120, height_accuracy=2)

        self.fly_home_land_and_disarm()

    def DCMClimbRate(self):
        '''Test the climb rate measurement in DCM with and without GPS'''
        self.wait_ready_to_arm()

        self.change_mode('QHOVER')
        self.arm_vehicle()
        self.set_rc(3, 2000)
        self.wait_altitude(30, 50, relative=True)

        # Start Descending
        self.set_rc(3, 1000)
        self.wait_climbrate(-5, -0.5, timeout=10)

        # Switch to DCM
        self.set_parameter('AHRS_EKF_TYPE', 0)
        self.delay_sim_time(5, reason="DCM to initialise")

        # Start Climbing
        self.set_rc(3, 2000)
        self.wait_climbrate(0.5, 5, timeout=10)

        # Kill any GPSs
        self.set_parameters({
            'SIM_GPS1_ENABLE': 0,
            'SIM_GPS2_ENABLE': 0,
        })
        self.delay_sim_time(5, reason="GPS disable to take effect")

        # Start Descending
        self.set_rc(3, 1000)
        self.wait_climbrate(-5, -0.5, timeout=10)

        # reboot SITL
        self.reboot_sitl(force=True)

    def RTL_AUTOLAND_1(self):
        '''test behaviour when RTL_AUTOLAND==1'''

        self.set_parameters({
            "RTL_AUTOLAND": 1,
        })

        # when RTL is entered and RTL_AUTOLAND is 1 we should fly home
        # then to the landing sequence.  This mission puts the landing
        # sequence well to the West of home so if we go directly there
        # we won't come within 200m of home
        wps = self.create_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            # fly North
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 30),
            # add a waypoint 1km North (which we will look for and trigger RTL
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1000, 0, 30),

            # *exciting* landing sequence is ~1km West and points away from Home.
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_LAND_START,
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, -1000, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, -1300, 15),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, -1600, 5),
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_LAND, 0, -1750, 0),
        ])
        self.check_mission_upload_download(wps)

        self.change_mode('AUTO')
        self.wait_ready_to_arm()

        self.arm_vehicle()
        self.wait_current_waypoint(3)  # will be 2km North here
        self.change_mode('RTL')

        self.wait_distance_to_home(100, 200, timeout=120)
        self.wait_current_waypoint(7)

        self.fly_home_land_and_disarm()

    def send_reposition_to_loc(self, loc):
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            0,
            1,  # reposition flags; 1 means "change to guided"
            0,
            0,
            int(loc.lat * 1e7),
            int(loc.lng * 1e7),
            20,    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )

    def reposition_to_loc(self, loc, accuracy=100):
        self.send_reposition_to_loc(loc)
        self.wait_location(
            loc,
            accuracy=accuracy,
            minimum_duration=20,
            timeout=120,
            height_accuracy=None,  # loiter altitude behaviour is not under test
        )

    def AHRSFlyForwardFlag(self):
        '''ensure FlyForward flag is set appropriately'''
        self.set_parameters({
            "LOG_DISARMED": 1,
            "LOG_REPLAY": 1,
        })
        self.reboot_sitl()

        self.wait_mode('FBWA')  # initial mode from parameter
        self.delay_sim_time(10, reason="FBWA log entries")
        self.change_mode('QHOVER')
        self.delay_sim_time(10, reason="QHOVER log entries")

        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(3, 2000)
        self.wait_altitude(20, 50, relative=True)
        self.context_collect('STATUSTEXT')
        self.change_mode('CRUISE')
        self.set_rc(3, 1500)
        self.wait_statustext('Transition started airspeed', check_context=True)
        self.wait_statustext('Transition airspeed reached', check_context=True)
        self.wait_statustext('Transition done', check_context=True)
        self.delay_sim_time(5, reason="transition data to be logged")
        self.change_mode('QHOVER')
        self.wait_airspeed(0, 5)
        self.delay_sim_time(5, reason="airspeed to drop")
        mlog_path = self.current_onboard_log_filepath()
        self.fly_home_land_and_disarm(timeout=600)

        mlog = self.dfreader_for_path(mlog_path)

        stage_require_fbwa = "require_fbwa"
        stage_wait_qhover = "wait_qhover"
        stage_verify_qhover_ff = "verify_qhover_ff"
        stage_wait_cruise = "wait_cruise"
        stage_cruise_wait_ff = "cruise_wait_ff"
        stage_qhover2 = "qhover2"
        stage_done = "done"
        stage = stage_require_fbwa
        msgs = {}
        seen_flag_set_in_cruise = False
        FF_BIT_MASK = (1 << 2)
        while stage != stage_done:
            m = mlog.recv_match()
            if m is None:
                raise NotAchievedException(f"Stuck in stage {stage}")
            m_type = m.get_type()
            msgs[m_type] = m

            if stage == stage_require_fbwa:
                if m_type == 'MODE':
                    if m.ModeNum == self.get_mode_from_mode_mapping('MANUAL'):
                        # manual to start with
                        continue
                    fbwa_num = self.get_mode_from_mode_mapping('FBWA')
                    print(f"{m.ModeNum=} {fbwa_num=}")
                    if m.ModeNum != fbwa_num:
                        raise ValueError(f"wanted mode={fbwa_num} got={m.ModeNum}")
                    continue
                if m_type == 'RFRN':
                    if not m.Flags & FF_BIT_MASK:
                        raise ValueError("Expected FF to be set in FBWA")
                    stage = stage_wait_qhover
                    continue
                continue

            if stage == stage_wait_qhover:
                if m_type == 'MODE':
                    qhover_num = self.get_mode_from_mode_mapping('QHOVER')
                    print(f"want={qhover_num} got={m.ModeNum}")
                    if m.ModeNum == qhover_num:
                        stage = stage_verify_qhover_ff
                        continue
                    continue
                continue

            if stage == stage_verify_qhover_ff:
                if m_type == 'RFRN':
                    if m.Flags & FF_BIT_MASK:
                        raise ValueError("Expected FF to be unset in QHOVER")
                    stage = stage_wait_cruise
                    continue
                continue

            if stage == stage_wait_cruise:
                if m_type == 'MODE':
                    want_num = self.get_mode_from_mode_mapping('CRUISE')
                    if m.ModeNum == want_num:
                        stage = stage_cruise_wait_ff
                        cruise_wait_ff_start = msgs['ATT'].TimeUS*1e-6
                        continue
                    continue
                continue

            if stage == stage_cruise_wait_ff:
                if m_type == 'MODE':
                    want_num = self.get_mode_from_mode_mapping('CRUISE')
                    if want_num != m.ModeNum:
                        if not seen_flag_set_in_cruise:
                            raise ValueError("Never saw FF get set")
                    if m.ModeNum == self.get_mode_from_mode_mapping('QHOVER'):
                        stage = stage_qhover2
                        continue
                    continue
                if m_type == 'RFRN':
                    flag_set = m.Flags & FF_BIT_MASK
                    now = msgs['ATT'].TimeUS*1e-6
                    delta_t = now - cruise_wait_ff_start
                    if delta_t < 8:
                        if flag_set:
                            raise ValueError("Should not see bit set")
                    if delta_t > 10:
                        if not flag_set and not seen_flag_set_in_cruise:
                            raise ValueError("Should see bit set")
                        seen_flag_set_in_cruise = True
                    continue
                continue

            if stage == stage_qhover2:
                '''bit should stay low for qhover 2'''
                if m_type == 'RFRN':
                    flag_set = m.Flags & FF_BIT_MASK
                    if flag_set:
                        raise ValueError("ff should be low in qhover")
                    continue
                if m_type == 'MODE':
                    if m.ModeNum != self.get_mode_from_mode_mapping('QHOVER'):
                        stage = stage_done
                        continue
                    continue
                continue

            raise NotAchievedException("Bad stage")

    def RTL_AUTOLAND_1_FROM_GUIDED(self):
        '''test behaviour when RTL_AUTOLAND==1 and entering from guided'''

        self.set_parameters({
            "RTL_AUTOLAND": 1,
        })

        # when RTL is entered and RTL_AUTOLAND is 1 we should fly home
        # then to the landing sequence.  This mission puts the landing
        # sequence well to the West of home so if we go directly there
        # we won't come within 200m of home
        wps = self.create_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            # fly North
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 30),
            # add a waypoint 1km North (which we will look for and trigger RTL
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1000, 0, 30),

            # *exciting* landing sequence is ~1km West and points away from Home.
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_LAND_START,
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, -1000, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, -1300, 15),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, -1600, 5),
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_LAND, 0, -1750, 0),
        ])
        self.check_mission_upload_download(wps)
        self.set_current_waypoint(0, check_afterwards=False)

        self.change_mode('AUTO')
        self.wait_ready_to_arm()

        here = self.get_location()
        guided_loc = self.offset_location_ne(here, 500, -500)

        self.arm_vehicle()
        self.wait_current_waypoint(3)  # will be 2km North here
        self.reposition_to_loc(guided_loc)
        self.send_cmd_do_set_mode('RTL')

        self.wait_distance_to_home(100, 200, timeout=120)
        self.wait_current_waypoint(7)

        self.fly_home_land_and_disarm()

    def WindEstimateConsistency(self):
        '''test that DCM and EKF3 roughly agree on wind speed and direction'''
        self.set_parameters({
            'SIM_WIND_SPD': 10,   # metres/second
            'SIM_WIND_DIR': 315,  # from the North-West
        })
        self.change_mode('TAKEOFF')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.delay_sim_time(180, reason="wind estimate data collection")
        mlog = self.dfreader_for_current_onboard_log()
        self.fly_home_land_and_disarm()

        self.progress("Inspecting dataflash log")
        match_start_time = None
        dcm = None
        xkf2 = None
        while True:
            m = mlog.recv_match(
                type=['DCM', 'XKF2'],
                blocking=True,
            )
            if m is None:
                raise NotAchievedException("Did not see wind estimates match")

            m_type = m.get_type()
            if m_type == 'DCM':
                dcm = m
            else:
                xkf2 = m
            if dcm is None or xkf2 is None:
                continue

            now = m.TimeUS * 1e-6

            matches_east = abs(dcm.VWE-xkf2.VWE) < 1.5
            matches_north = abs(dcm.VWN-xkf2.VWN) < 1.5

            matches = matches_east and matches_north

            if not matches:
                match_start_time = None
                continue

            if match_start_time is None:
                match_start_time = now
                continue

            if now - match_start_time > 60:
                self.progress("Wind estimates correlated")
                break

    def QLoiterRecovery(self):
        '''test QLOITER recovery from bad attitude'''
        self.install_example_script_context("sim_arming_pos.lua")
        self.install_terrain_handlers_context()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "AHRS_EKF_TYPE": 10,
            "EK3_ENABLE": 0,
            "LOG_DISARMED": 1,
            "Q_LAND_FINAL_SPD" : 2,
            "HOME_RESET_ALT" : -1,
            # disable simulated battery voltage sag so the repeated max-thrust
            # recoveries are not slowed by it
            "SIM_BATT_RES_OHM" : 0,
        })

        self.reboot_sitl(check_position=True)

        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "SIM_APOS_ENABLE" : 1,
            "SIM_APOS_PIT" : -70,
            "SIM_APOS_POS_D" : -200,
            "SIM_APOS_POS_E" : 400,
            "SIM_APOS_POS_N" : 200,
            "SIM_APOS_RLL" : 150,
            "SIM_APOS_VEL_X" : 40.0,
            "SIM_APOS_VEL_Y" : 0.0,
            "SIM_APOS_VEL_Z" : 0.0,
            "SIM_APOS_YAW" : 250,
            "SIM_APOS_GX" : 0,
            "SIM_APOS_GY" : 0,
            "SIM_APOS_GZ" : 0,
            "SIM_APOS_MODE" : 19, # QLOITER
            })

        self.scripting_restart()
        self.wait_text("Loaded arm pose", check_context=True)
        self.wait_ready_to_arm()

        # try to climb once in QLOITER
        self.set_rc(3, 2000)

        # don't start QAssist, let QLOITER do the recovery
        self.set_parameter("Q_ASSIST_SPEED", 0)

        NTESTS = 20
        for t in range(NTESTS):
            self.change_mode("FBWA")
            self.delay_sim_time(3, reason="mode change to stabilise")
            self.progress("Fast Recovery test %u" % t)
            self.arm_vehicle(force=True)
            self.wait_groundspeed(0, 2, timeout=15)
            final_alt = self.assert_receive_message('TERRAIN_REPORT').current_height
            if final_alt < 100:
                raise NotAchievedException(f"Final alt {final_alt:.1f}")

            self.disarm_vehicle(force=True)

        self.progress("Setup for inverted slow recovery")
        self.set_parameters({
            "SIM_APOS_ENABLE" : 1,
            "SIM_APOS_PIT" : 0,
            "SIM_APOS_POS_D" : -200,
            "SIM_APOS_POS_E" : 400,
            "SIM_APOS_POS_N" : 200,
            "SIM_APOS_RLL" : 180,
            "SIM_APOS_VEL_X" : 0.0,
            "SIM_APOS_VEL_Y" : 0.0,
            "SIM_APOS_VEL_Z" : 0.0,
            "SIM_APOS_GX" : 0,
            "SIM_APOS_GY" : 0,
            "SIM_APOS_GZ" : 0,
            "SIM_APOS_MODE" : 19, # QLOITER
            })

        for t in range(NTESTS):
            self.change_mode("FBWA")
            self.delay_sim_time(3, reason="mode change to stabilise")
            self.progress("Slow Recovery test %u" % t)
            self.arm_vehicle(force=True)
            self.wait_attitude(desroll=0, despitch=0, timeout=10, tolerance=5)
            self.wait_groundspeed(0, 2, timeout=10)
            final_alt = self.assert_receive_message('TERRAIN_REPORT').current_height
            if final_alt < 100:
                raise NotAchievedException(f"Final alt {final_alt:.1f}")
            self.disarm_vehicle(force=True)

        self.set_parameter("SIM_APOS_ENABLE", 0)
        self.arm_vehicle(force=True)
        self.change_mode("QLAND")
        self.wait_disarmed(timeout=300) # give quadplane a long time to land

    def SimBatteryResistance(self):
        '''check SIM_BATT_RES_OHM controls simulated battery voltage sag under load'''
        self.set_parameters({
            # an analog monitor reports the simulated (sagged) battery voltage
            "BATT_MONITOR": 4,  # 4 is analog volt+curr
            # unlimited capacity pins the resting voltage at SIM_BATT_VOLTAGE, so
            # any drop in the reported voltage is purely sag (current * resistance)
            "SIM_BATT_CAP_AH": 0,
            "SIM_BATT_VOLTAGE": 12.6,
            # keep battery failsafes out of the way while we deliberately sag the pack
            "BATT_LOW_VOLT": 0,
            "BATT_CRT_VOLT": 0,
            "BATT_FS_LOW_ACT": 0,
            "BATT_FS_CRT_ACT": 0,
        })
        self.reboot_sitl()  # BATT_MONITOR change requires a reboot

        # put the motors under a steady hover load
        self.takeoff(20, mode="QHOVER")

        def hover_voltage():
            # let the 10Hz sim voltage filter settle, then average a few samples
            self.delay_sim_time(2, "let hover voltage settle")
            samples = 10
            total = 0
            for _ in range(samples):
                m = self.assert_receive_message('BATTERY_STATUS', timeout=5)
                total += m.voltages[0] * 0.001  # mV -> V
            return total / samples

        # with sag disabled the pack should read close to its resting voltage
        self.set_parameter("SIM_BATT_RES_OHM", 0)
        v_no_sag = hover_voltage()
        self.progress(f"hover voltage, sag disabled: {v_no_sag:.4f}V")
        if abs(v_no_sag - 12.6) > 0.2:
            raise NotAchievedException(
                f"Expected ~resting voltage with sag disabled, got {v_no_sag:.4f}V")

        # introducing resistance should sag the voltage under the same load
        hover_voltage_ohms = 0.05
        self.set_parameter("SIM_BATT_RES_OHM", hover_voltage_ohms)
        v_sag = hover_voltage()
        self.progress(f"hover voltage, {hover_voltage_ohms:.4f}ohm: {v_sag:.4f}V")
        if v_sag > v_no_sag - 0.3:
            raise NotAchievedException(
                f"Expected voltage sag with resistance, got {v_sag:.4f}V (no-sag {v_no_sag:.4f}V)")

        # more resistance should sag the voltage further still
        hover_voltage_more_ohms = 0.1
        self.set_parameter("SIM_BATT_RES_OHM", hover_voltage_more_ohms)
        v_more_sag = hover_voltage()
        self.progress(f"hover voltage, {hover_voltage_more_ohms:.4f}ohm: {v_more_sag:.4f}V")
        if v_more_sag > v_sag - 0.2:
            raise NotAchievedException(
                f"Expected more sag at higher resistance, got {v_more_sag:.4f}V"
                f" ({hover_voltage_more_ohms:.4f}ohm {v_sag:.4f}V)")

        # restore full thrust before landing so the RTL is not handicapped
        self.set_parameter("SIM_BATT_RES_OHM", 0)
        self.do_RTL()

    def CruiseRecovery(self):
        '''test QAssist recovery in CRUISE mode from bad attitude'''
        self.install_example_script_context("sim_arming_pos.lua")
        self.install_terrain_handlers_context()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "AHRS_EKF_TYPE": 10,
            "EK3_ENABLE": 0,
            "LOG_DISARMED": 1,
            "Q_LAND_FINAL_SPD" : 2,
            "HOME_RESET_ALT" : -1,
            # disable simulated battery voltage sag so the repeated max-thrust
            # recoveries are not slowed by it
            "SIM_BATT_RES_OHM" : 0,
            # demand AIRSPEED_CRUISE in CRUISE rather than deriving the
            # target from the throttle stick.  By default centre stick
            # asks for the midpoint of AIRSPEED_MIN..AIRSPEED_MAX, which
            # for this frame is 24m/s - exactly the bottom of the
            # AIRSPEED_CRUISE+-1 band checked below.
            "FLIGHT_OPTIONS" : 8,  # CRUISE_TRIM_AIRSPEED
        })

        self.reboot_sitl(check_position=True)

        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "SIM_APOS_ENABLE" : 1,
            "SIM_APOS_PIT" : -70,
            "SIM_APOS_POS_D" : -200,
            "SIM_APOS_POS_E" : 400,
            "SIM_APOS_POS_N" : 200,
            "SIM_APOS_RLL" : 150,
            "SIM_APOS_VEL_X" : 40.0,
            "SIM_APOS_VEL_Y" : 0.0,
            "SIM_APOS_VEL_Z" : 0.0,
            "SIM_APOS_YAW" : 250,
            "SIM_APOS_GX" : 0,
            "SIM_APOS_GY" : 0,
            "SIM_APOS_GZ" : 0,
            "SIM_APOS_MODE" : 7, # CRUISE
            })

        self.scripting_restart()
        self.wait_text("Loaded arm pose", check_context=True)
        self.wait_ready_to_arm()

        # set cruise target airspeed
        self.set_rc(3, 1500)

        target_airspeed = self.get_parameter("AIRSPEED_CRUISE")

        NTESTS = 20
        for t in range(NTESTS):
            self.change_mode("FBWA")
            self.delay_sim_time(3, reason="mode change to stabilise")
            self.progress("Fast CRUISE Recovery test %u" % t)
            self.arm_vehicle(force=True)
            self.delay_sim_time(3, reason="recovery to begin")
            # reset target alt and heading using stick inputs
            self.set_rc(2, 1600)
            self.set_rc(2, 1500)
            self.set_rc(1, 1600)
            self.set_rc(1, 1500)
            self.wait_attitude(desroll=0, despitch=0, timeout=10, tolerance=10)
            self.wait_airspeed(target_airspeed-1, target_airspeed+1)
            final_alt = self.assert_receive_message('TERRAIN_REPORT').current_height
            if final_alt < 100:
                raise NotAchievedException(f"Final alt {final_alt:.1f}")

            self.disarm_vehicle(force=True)

        self.progress("Setup for inverted slow recovery")
        self.set_parameters({
            "SIM_APOS_ENABLE" : 1,
            "SIM_APOS_PIT" : 0,
            "SIM_APOS_POS_D" : -200,
            "SIM_APOS_POS_E" : 400,
            "SIM_APOS_POS_N" : 200,
            "SIM_APOS_RLL" : 180,
            "SIM_APOS_VEL_X" : 0.0,
            "SIM_APOS_VEL_Y" : 0.0,
            "SIM_APOS_VEL_Z" : 0.0,
            "SIM_APOS_GX" : 0,
            "SIM_APOS_GY" : 0,
            "SIM_APOS_GZ" : 0,
            "SIM_APOS_MODE" : 7, # CRUISE
            })

        for t in range(NTESTS):
            self.change_mode("FBWA")
            self.delay_sim_time(3, reason="mode change to stabilise")
            self.progress("Slow CRUISE Recovery test %u" % t)
            self.arm_vehicle(force=True)
            self.delay_sim_time(3, reason="recovery to begin")
            # reset target alt and heading using stick inputs
            self.set_rc(2, 1600)
            self.set_rc(2, 1500)
            self.set_rc(1, 1600)
            self.set_rc(1, 1500)
            self.wait_attitude(desroll=0, despitch=0, timeout=10, tolerance=10)
            self.wait_airspeed(target_airspeed-1, target_airspeed+1)
            final_alt = self.assert_receive_message('TERRAIN_REPORT').current_height
            if final_alt < 100:
                raise NotAchievedException(f"Final alt {final_alt:.1f}")
            self.disarm_vehicle(force=True)

        self.set_parameter("SIM_APOS_ENABLE", 0)
        self.arm_vehicle(force=True)
        self.change_mode("QLAND")
        self.wait_disarmed(timeout=300) # give quadplane a long time to land

    def FastInvertedRecovery(self):
        '''test recovery from inverted flight is fast'''

        self.set_parameters({
            "Q_A_ACC_R_MAX": 200,
            "Q_A_ACC_P_MAX": 200,
            "Q_A_ACC_Y_MAX": 200,
            "Q_A_RATE_R_MAX": 50,
            "Q_A_RATE_P_MAX": 50,
            "Q_A_RATE_Y_MAX": 50,
        })

        self.wait_ready_to_arm()
        self.takeoff(60, mode='GUIDED', timeout=100)

        self.context_collect('STATUSTEXT')
        self.set_rc(3, 1500)
        self.change_mode('CRUISE')
        self.wait_statustext("Transition done", check_context=True)

        self.progress("Go to inverted flight")
        self.run_auxfunc(43, 2)
        self.wait_roll(180, 3, absolute_value=True)
        self.delay_sim_time(10, reason="inverted flight to stabilise")

        initial_altitude = self.get_altitude(relative=True, timeout=2)
        self.change_mode('QHOVER')

        self.wait_roll(0, 3, absolute_value=True)

        recovery_altitude = self.get_altitude(relative=True, timeout=2)
        alt_change = initial_altitude - recovery_altitude

        self.progress("Recovery AltChange %.1fm" % alt_change)

        # stop asking for inverted flight.  Aux function state is not a
        # parameter, so context_pop() does not clear it, and this test
        # does not reboot - without this the next test on this worker
        # starts with inverted flight still commanded.
        self.run_auxfunc(43, 0)

        max_alt_change = 3
        if alt_change > max_alt_change:
            raise NotAchievedException("Recovery AltChange too high %.1f > %.1f" % (alt_change, max_alt_change))
        self.fly_home_land_and_disarm()

    def DoRepositionTerrain(self):
        '''test handling of DO_REPOSITION with terrain alt'''
        self.install_terrain_handlers_context()
        self.start_subtest("test reposition with terrain alt")
        self.wait_ready_to_arm()

        dest_alt = 45
        dest = Location(SITL_START_LOCATION.lat,
                        SITL_START_LOCATION.lng,
                        dest_alt,
                        AltFrame.ABOVE_TERRAIN)

        self.set_parameters({
            'Q_GUIDED_MODE': 1,
        })

        self.takeoff(30, mode='GUIDED')

        # fly to higher ground
        self.send_do_reposition(dest)
        self.wait_location(
            dest,
            accuracy=200,
            timeout=600,
            height_accuracy=None,  # dest's altitude is above-terrain; alt checked below
        )
        self.wait_altitude(
            dest_alt-10,
            dest_alt+10,  # use a 10m buffer as the plane needs to go up and down a bit to maintain terrain distance
            minimum_duration=10,
            timeout=50,  # includes time for the terrain altitude to settle
            relative=False,
            altitude_source="TERRAIN_REPORT.current_height"
        )

        # remember the range of heights we go through in the tests
        start_alt = self.assert_receive_message('TERRAIN_REPORT').current_height
        terrain_height_min = start_alt
        terrain_height_max = start_alt

        def terrain_height_range(mav, m):
            if m.get_type() == 'TERRAIN_REPORT':
                nonlocal terrain_height_min, terrain_height_max
                terrain_height_min = min(terrain_height_min, m.current_height)
                terrain_height_max = max(terrain_height_max, m.current_height)

        self.install_message_hook_context(terrain_height_range)

        # two locations 500m apart
        loc1 = self.offset_location_ne(dest, -250, 0)
        loc1.set_alt_m(100, AltFrame.ABOVE_TERRAIN)

        loc2 = self.offset_location_ne(dest, 250, 0)
        loc2.set_alt_m(150, AltFrame.ABOVE_TERRAIN)

        loc3 = loc2.copy()
        loc3.set_alt_m(100, AltFrame.ABOVE_TERRAIN)

        positions = [
            ("Loc1", loc1),
            ("Loc2", loc2),
            ("Loc1", loc1),
            ("Loc3", loc3),
            ("Loc1", loc1),
            ("Loc3", loc3),
            ("Loc1", loc1),
            ("Loc3", loc3),
            ("Loc2", loc2),
            ("Loc3", loc3),
            ("Loc2", loc2),
        ]
        for (name, loc) in positions:
            start_alt = self.assert_receive_message('TERRAIN_REPORT').current_height
            terrain_height_min = start_alt
            terrain_height_max = start_alt

            loc_alt = loc.get_alt_m(AltFrame.ABOVE_TERRAIN)
            self.progress(f"Flying to {name} at {loc_alt:.1f} from {start_alt:.1f}")
            self.send_do_reposition(loc)

            self.wait_location(
                loc,
                accuracy=10,
                timeout=600,
                height_accuracy=None,  # loc's altitude is above-terrain; alt checked below
            )
            self.wait_altitude(
                loc_alt-5,
                loc_alt+5,
                minimum_duration=10,
                timeout=40,  # includes time for the terrain altitude to settle
                relative=False,
                altitude_source="TERRAIN_REPORT.current_height"
            )
            self.wait_groundspeed(0, 2)
            self.wait_altitude(
                loc_alt-5,
                loc_alt+5,
                minimum_duration=10,
                timeout=30,
                relative=False,
                altitude_source="TERRAIN_REPORT.current_height"
            )
            min_alt_ok = min(start_alt, loc_alt) - 10
            max_alt_ok = max(start_alt, loc_alt) + 10
            self.progress(f"theight {terrain_height_min:.0f} to {terrain_height_max:.0f} accept {min_alt_ok:.0f}:{max_alt_ok:.0f}") # noqa:E501
            if terrain_height_min < min_alt_ok or terrain_height_max > max_alt_ok:
                raise NotAchievedException(f"terrain range breach {start_alt:.1f} {terrain_height_min:.1f} {terrain_height_max:.1f}")  # noqa:E501

        self.change_mode("QLAND")
        self.mav.motors_disarmed_wait()

    def DoRepositionTerrain2(self):
        '''test handling of DO_REPOSITION terrain alt2'''
        self.install_terrain_handlers_context()
        self.start_subtest("test reposition terrain alt2")

        takeoff_loc = Location(-35.28243788, 149.00502473, 583.7, AltFrame.ABSOLUTE)
        takeoff_alt_amsl = takeoff_loc.get_alt_m(AltFrame.ABSOLUTE)
        self.customise_SITL_commandline(
            ["--home", f"{takeoff_loc.lat},{takeoff_loc.lng},{takeoff_alt_amsl},0"]
        )
        self.reboot_sitl(check_position=False)
        self.wait_ready_to_arm()

        self.set_parameters({
            'Q_GUIDED_MODE': 1,
        })

        self.takeoff(75, mode='GUIDED', timeout=60)

        # remember the range of heights we go through in the tests
        start_alt = self.assert_receive_message('TERRAIN_REPORT').current_height
        terrain_height_min = start_alt
        terrain_height_max = start_alt

        def terrain_height_range(mav, m):
            if m.get_type() == 'TERRAIN_REPORT':
                nonlocal terrain_height_min, terrain_height_max
                terrain_height_min = min(terrain_height_min, m.current_height)
                terrain_height_max = max(terrain_height_max, m.current_height)

        self.install_message_hook_context(terrain_height_range)

        loc1 = Location(-35.27502040, 148.98635977, 75, AltFrame.ABOVE_TERRAIN)
        loc2 = Location(-35.28505202, 148.98604378, 75, AltFrame.ABOVE_TERRAIN)

        loc3 = Location(-35.27502040, 148.98635977, 120, AltFrame.ABOVE_TERRAIN)
        loc4 = Location(-35.28505202, 148.98604378, 120, AltFrame.ABOVE_TERRAIN)

        loc5 = Location(-35.28505202, 148.98604378, 100, AltFrame.ABOVE_TERRAIN)

        positions = [
            ("Loc1", loc1),
            ("Loc2", loc2),
            ("Loc1", loc1),
            ("Loc2", loc2),
            ("Loc1", loc1),
            ("Loc4", loc4),
            ("Loc3", loc3),
            ("Loc2", loc2),
            ("Loc5", loc5),
            ("Loc1", loc1),
            ("Loc5", loc5),
            ("Loc1", loc1),
        ]
        for (name, loc) in positions:
            start_alt = self.assert_receive_message('TERRAIN_REPORT').current_height
            terrain_height_min = start_alt
            terrain_height_max = start_alt

            loc_alt = loc.get_alt_m(AltFrame.ABOVE_TERRAIN)
            self.progress(f"Flying to {name} at {loc_alt:.1f} from {start_alt:.1f}")
            self.send_do_reposition(loc)

            self.wait_location(
                loc,
                accuracy=10,
                timeout=600,
                height_accuracy=None,  # loc's altitude is above-terrain; alt checked below
            )
            self.wait_altitude(
                loc_alt-5,
                loc_alt+5,
                minimum_duration=10,
                timeout=40,  # includes time for the terrain altitude to settle
                relative=False,
                altitude_source="TERRAIN_REPORT.current_height"
            )

            self.wait_groundspeed(0, 2)
            self.wait_altitude(
                loc_alt-5,
                loc_alt+5,
                minimum_duration=10,
                timeout=30,
                relative=False,
                altitude_source="TERRAIN_REPORT.current_height"
            )
            min_alt_ok = min(start_alt, loc_alt) - 10
            max_alt_ok = max(start_alt, loc_alt) + 25
            self.progress(f"theight {terrain_height_min:.0f} to {terrain_height_max:.0f} accept {min_alt_ok:.0f}:{max_alt_ok:.0f}") # noqa:E501
            if terrain_height_min < min_alt_ok or terrain_height_max > max_alt_ok:
                raise NotAchievedException(f"terrain range breach {start_alt:.1f} {terrain_height_min:.1f} {terrain_height_max:.1f}") # noqa:E501

        self.change_mode("QLAND")
        self.mav.motors_disarmed_wait()
        self.reset_SITL_commandline()

    def VTOLTakeoffNoTailHold(self):
        '''check the taildragger tail hold is not applied in a VTOL takeoff'''
        tdrag_elev = 50
        self.set_parameters({
            "TKOFF_TDRAG_ELEV": tdrag_elev,
            "TKOFF_TDRAG_SPD1": 10,
        })

        # work out the elevator output which would be seen if the tail was held down
        trim = self.get_parameter("SERVO2_TRIM")
        if self.get_parameter("SERVO2_REVERSED") == 0:
            travel = self.get_parameter("SERVO2_MAX") - trim
        else:
            travel = self.get_parameter("SERVO2_MIN") - trim
        hold_pwm = int(trim + travel * tdrag_elev * 0.01)

        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 10),
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_LAND, 0, 0, 0),
        ])
        self.change_mode('AUTO')
        self.wait_ready_to_arm()

        # collect every elevator output sent through the climb, so the
        # number of samples does not depend on how busy the machine is
        self.context_set_message_rate_hz('SERVO_OUTPUT_RAW', 50)
        self.context_collect('SERVO_OUTPUT_RAW')
        self.arm_vehicle()
        self.wait_altitude(5, 100, relative=True, timeout=60)
        samples = self.context_stop_collecting('SERVO_OUTPUT_RAW')
        total_count = len(samples)
        held_count = len([m for m in samples if abs(m.servo2_raw - hold_pwm) <= 2])
        self.progress(f"Elevator at the tail hold value in {held_count} of {total_count} samples")
        if total_count < 10:
            raise NotAchievedException("Not enough elevator samples")
        if held_count > total_count * 0.5:
            raise NotAchievedException("Tail held down in VTOL takeoff")

        self.wait_disarmed(timeout=120)

    def RudderArmedTakeoffRequiresNeutralThrottle(self):
        '''check rudder must be neutral before VTOL takeoff allowed'''
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 10),
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_LAND, 0, 0, 0),
        ])
        self.upload_simple_relhome_mission
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.set_rc(4, 2000)
        self.wait_armed()
        self.wait_altitude(-1, 1, relative=True, minimum_duration=10)
        self.set_rc(4, 1500)
        self.wait_altitude(5, 1000, relative=True)
        self.zero_throttle()
        self.wait_disarmed(timeout=60)

    def RudderArmingWithARMING_CHECK_THROTTLEUnset(self) -> None:
        '''check arming behaviour with ARMING_CHECK_THROTTLE unset'''
        self.wait_ready_to_arm()

        self.start_subtest("Should not be able to arm with mid-stick throttle")
        self.set_rc_from_map({3: 1500, 4: 2000})
        w = vehicle_test_suite.WaitAndMaintainDisarmed(self, minimum_duration=10)
        w.run()
        self.set_rc(4, 1500)
        self.disarm_vehicle()

        self.clear_parameter_bit("RC_OPTIONS", 5)
        self.start_subtest("Should be able to arm with mid-stick throttle")
        self.set_rc_from_map({3: 1500, 4: 2000})
        self.wait_armed()
        self.set_rc(4, 1500)
        self.disarm_vehicle()

    def ScriptedArmingChecksApplet(self):
        """ Applet for Arming Checks will prevent a vehicle from arming based on scripted checks
            """
        self.start_subtest("Scripted Arming Checks Applet validation")
        self.context_collect("STATUSTEXT")

        applet_script = "arming-checks.lua"
        """Initialize the FC"""
        self.set_parameter("SCR_ENABLE", 1)
        self.install_applet_script_context(applet_script)
        self.reboot_sitl()
        self.wait_ekf_happy()
        self.wait_text("ArduPilot Ready", check_context=True)
        self.wait_text("Arming Checks .* loaded", timeout=30, check_context=True, regex=True)
        '''self.install_messageprinter_handlers_context(['PARAM_VALUE'])'''

        self.start_subsubtest("ArmCk: Q_RTL_ALT must be legal")
        self.set_parameter("SCALING_SPEED", 22)
        self.set_parameter("Q_RTL_ALT", 150)
        self.assert_prearm_failure("ArmCk: fail: Q_RTL_ALT too high", other_prearm_failures_fatal=False)
        self.set_parameter("Q_RTL_ALT", 120)
        self.wait_text("clear: Q_RTL_ALT", check_context=True)

        self.start_subsubtest("ArmCk: Q_RTL vs QLand")
        ''' this is only a warning'''
        self.set_parameter("Q_OPTIONS", 33)
        self.wait_text("ArmCk: note: Q will RTL", check_context=True)
        self.set_parameter("Q_OPTIONS", 1)
        self.wait_text("ArmCk: note: Q will land", check_context=True)

    def FenceRelative_TakeoffMode(self):
        '''method for the FenceRelative test to call'''
        return 'QLOITER'

    def terrain_avoid_applet_setup(self, cmtc_enable):
        '''load quadplane_terrain_avoid.lua at the Top of the World, check we
        have terrain data there, and leave the vehicle in AUTO with the
        mission loaded and the applet activated'''
        self.start_subtest("Terrain Avoidance Load and Start")

        # We do this in a real-world scenario in Alaska where we take off from the Top of the World
        # and fly a mission that goes down into the valley to purposefully trigger Pitcing, Quading and CMTC events
        topofworld_loc = Location(64.1624778, -139.8402246, 1109.0, AltFrame.ABSOLUTE)
        topofworld_alt_amsl = topofworld_loc.get_alt_m(AltFrame.ABSOLUTE)
        self.customise_SITL_commandline(
            ["--home", f"{topofworld_loc.lat},{topofworld_loc.lng},{topofworld_alt_amsl},0"]
        )

        self.context_collect("STATUSTEXT")

        # want 30m STRM data. This has to be set before install_terrain_handlers_context() is called
        self.set_parameters({
            "TERRAIN_ENABLE": 1,
            "TERRAIN_SPACING": 30,
            "TERRAIN_FOLLOW": 1,
            "TERRAIN_OFS_MAX": 0,
            # Turn off input shaping, it makes the plane respond slightly slower which throws the whole test off.
            "RLL2SRV_ACCEL": 0,
            "PTCH2SRV_ACCEL": 0,
        })

        self.install_terrain_handlers_context()
        self.reboot_sitl(check_position=False)

        self.set_parameters({
            "SCR_ENABLE": 1,
            # need to give some cycles to lua.  20 was not enough on a
            # 16-core machine running the suite --parallel=32: the
            # applet's detection messages went missing entirely
            # ("Failed to receive text: terravoid: high terrain detected")
            "SIM_SPEEDUP": 10,
            "RC7_OPTION": 305,
            "RTL_AUTOLAND": 2,
            "RNGFND1_TYPE": 100,
        })

        self.install_applet_script_context("quadplane_terrain_avoid.lua")
        self.install_script_module_context(self.script_modules_source_path("mavlink_wrappers.lua"), "mavlink_wrappers.lua")
        self.reboot_sitl(check_position=False)
        self.wait_ready_to_arm()

        self.wait_text("Terrain Avoid .* script loaded", regex=True, check_context=True)
        self.set_parameters({
            "TA_CMTC_ENABLE": cmtc_enable,
            "TA_CMTC_RAD": 80,
            "TA_ALT_MAX": 250,
            "WP_LOITER_RAD": 150,
            "RNGFND1_SCALING": 10,
            "RNGFND1_PIN": 0,
            "RNGFND1_MAX": 100,
            "SIM_SONAR_SCALE": 10,
        })

        # This mission triggers an interesting selection of "Pitching", "Quading" and "CMTC" events
        # it's not always consistent, perhaps due to wind, so the tests try to accommodate variances.
        filename = "TopOfTheWorldShort.waypoints"
        self.progress("Flying mission %s" % filename)
        num_wp = self.load_mission(filename)
        self.progress("Mission items %d" % num_wp)

        self.change_mode("AUTO")

        # check that we got terrain data, this test doesn't work if we don't have the correct terrain.
        loc = self.get_location()

        lng_int = int(loc.lng * 1e7)
        lat_int = int(loc.lat * 1e7)

        tstart = self.get_sim_time_cached()
        last_terrain_report_pending = -1
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > 600:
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

            self.delay_sim_time(1, reason="terrain tile download interval")

        self.progress(self.dump_message_verbose(report))
        self.wait_ready_to_arm()

        # TopOfTheWord "ground" is at over 1km altitude
        expected_terrain_height = 1101
        if abs(report.terrain_height - expected_terrain_height) > 1.0:
            raise NotAchievedException("Expected terrain height=%f got=%f" %
                                       (expected_terrain_height, report.terrain_height))

        self.set_rc(7, 1000)
        self.wait_text("TerrAvoid: activated", check_context=True)
        self.set_rc(7, 2000)
        self.wait_text("TerrAvoid: deactivated", check_context=True)
        self.set_rc(7, 1000)
        self.wait_text("TerrAvoid: activated", check_context=True)

        self.progress("TERRAIN_FOLLOW is %f" % self.get_parameter('TERRAIN_FOLLOW'))
        self.progress("TERRAIN_LOOKAHD is %f" % self.get_parameter('TERRAIN_LOOKAHD'))
        self.progress("TERRAIN_OFS_MAX is %f" % self.get_parameter('TERRAIN_OFS_MAX'))
        self.progress("ROLL_LIMIT_DEG is %f" % self.get_parameter('ROLL_LIMIT_DEG'))

    def terrain_avoid_applet_teardown(self):
        '''undo terrain_avoid_applet_setup'''
        # autotest doesn't like this location, so need to move back to Dalby before finishing
        self.customise_SITL_commandline(
            ["--home", "-27.274439,151.290064,343.0,0"]
        )
        self.reboot_sitl()

    def TerrainAvoidApplet(self):
        '''Terrain Avoidance with CMTC'''
        self.terrain_avoid_applet_setup(cmtc_enable=1)

        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_text("TerrAvoid: close to home", check_context=True)
        self.wait_waypoint(2, 4, max_dist_to_final_wp_m=100)
        self.wait_text("TerrAvoid: away from home", check_context=True, regex=True)
        self.wait_text("TerrAvoid: CMTC loiter left", check_context=True, regex=True)
        self.progress("CMTC alt #1 is %f" % self.get_altitude(relative=False, timeout=2))
        # wait for CMTC to gain altitude 1170m +-20
        self.wait_altitude(1150, 1190, timeout=60, relative=False, minimum_duration=5)

        self.wait_text("TerrAvoid: CMTC Done|TerrAvoid: Quading overrides CMTC", check_context=True, regex=True, timeout=60)
        self.wait_text("TerrAvoid: CMTC loiter left", check_context=True, regex=True, timeout=60)
        self.progress("CMTC alt #2 is %f" % self.get_altitude(relative=False, timeout=2))
        # wait for CMTC to gain altitude to 1125m +- 55
        self.wait_altitude(1070, 1180, timeout=60, relative=False, minimum_duration=5)
        self.wait_text("TerrAvoid: CMTC Done|TerrAvoid: Quading overrides CMTC", check_context=True, regex=True)

        self.wait_text("TerrAvoid: high terrain detected", check_context=True, regex=True, timeout=60)
        self.wait_text("TerrAvoid: CMTC loiter left", check_context=True, regex=True)
        self.progress("CMTC alt #3 is %f" % self.get_altitude(relative=False, timeout=2))
        # 1020 +- 20
        self.wait_altitude(1000, 1040, timeout=120, relative=False, minimum_duration=5)
        self.wait_text("TerrAvoid: CMTC STOP", check_context=True, regex=True)
        self.wait_text("TerrAvoid: CMTC Done", check_context=True, regex=True)

        # The applet reacts to terrain as it comes into range, so the
        # remaining avoidance events are emergent behaviour; which of CMTC,
        # quading and pitching handles any given piece of terrain depends
        # on exactly where the vehicle is when the terrain is seen.  A CMTC
        # climb which starts a little earlier quite legitimately takes the
        # vehicle over terrain which would otherwise have needed pitching.
        # So fly the rest of the mission and afterwards check that the
        # applet did the work, rather than demanding one exact sequence.
        self.wait_statustext('Land complete', timeout=600)
        self.wait_disarmed(timeout=120) # give quadplane a long time to land

        # A CMTC climb can be ended by quading taking over instead of
        # running to its STOP/Done pair - the waits above accept either
        # ending - so each climb quading took over is one fewer STOP/Done
        # to expect.  Which ending each climb gets is the emergent
        # behaviour this test says above that it does not police.  Count
        # the climbs started as before, and discount the endings by the
        # ones which were overridden.
        overridden = self.statustext_count_in_collections("TerrAvoid: Quading overrides CMTC")
        self.progress("CMTC climbs taken over by quading: %u" % overridden)

        for (text, count) in [
                ("TerrAvoid: CMTC loiter", 4),
                ("TerrAvoid: CMTC STOP", max(0, 4 - overridden)),
                ("TerrAvoid: CMTC Done", max(0, 4 - overridden)),
                ("TerrAvoid: Quading started", 1),
                ("TerrAvoid: Quading DONE", 1),
                ("TerrAvoid: terrain Ok", 1),
        ]:
            self.assert_statustext_count_in_collections(text, count)

        self.terrain_avoid_applet_teardown()

    def TerrainAvoidAppletPitching(self):
        '''Terrain Avoidance pitching with CMTC disabled'''
        # With CMTC disabled the applet can no longer climb over terrain
        # before reaching it, so pitching (and quading) are the only tools
        # it has left.  That makes the pitching path deterministic in a way
        # the CMTC-enabled flight in TerrainAvoidApplet is not.
        self.terrain_avoid_applet_setup(cmtc_enable=0)

        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_text("TerrAvoid: close to home", check_context=True)

        self.wait_statustext('Land complete', timeout=600)
        self.wait_disarmed(timeout=120) # give quadplane a long time to land

        for (text, count) in [
                ("TerrAvoid: Pitching started", 1),
                ("TerrAvoid: Pitching DONE", 1),
                ("TerrAvoid: terrain Ok", 1),
        ]:
            self.assert_statustext_count_in_collections(text, count)

        # ... and TA_CMTC_ENABLE really did disable CMTC:
        seen = self.statustext_count_in_collections("TerrAvoid: CMTC")
        if seen:
            raise NotAchievedException("CMTC ran with TA_CMTC_ENABLE=0 (%u times)" % seen)

        self.terrain_avoid_applet_teardown()

    def TakeoffCheck(self):
        '''Test takeoff check - auto mode'''
        self.set_parameters({
            "AHRS_EKF_TYPE": 10,
            'SIM_ESC_TELEM': 1,
        })

        self.start_subtest("Test blocking doesn't occur with in-range RPM")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            'SIM_VIB_MOT_MAX': 150, # Hz, 9000 RPM, ensures the test fails if check occurs after takeoff starts
            'SIM_ESC_ARM_RPM': 1000,
            'Q_TKOFF_RPM_MIN': 900,
            'Q_TKOFF_RPM_MAX': 1100,
        })
        # take off far enough that the climb outlasts the check's 2s
        # warning timer: a 1m takeoff finishes while the timer is still
        # running, so it only sometimes caught the spurious warning
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 5),
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_LAND, 0, 0, 0),
        ])
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_current_waypoint(2)
        self.wait_disarmed()
        self.set_current_waypoint(0, check_afterwards=False)
        # ensure no spurious takeoff blocked warnings during spoolup
        for m in self.context_collection('STATUSTEXT'):
            if "Takeoff blocked" in m.text:
                raise NotAchievedException("Spurious takeoff blocked message: %s" % m.text)
        self.context_pop()

        self.start_subtest("Ensure blocked if motors don't spool up")
        self.context_push()
        self.set_parameters({
            'SIM_ESC_ARM_RPM': 500,
            'Q_TKOFF_RPM_MIN': 1000,
        })
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.test_takeoff_check_mode("AUTO", force_disarm=True)
        self.context_pop()

        self.start_subtest("Ensure blocked if virtual motors are missing virtual props")
        self.context_push()
        self.set_parameters({
            'Q_TKOFF_RPM_MIN': 1,
            'Q_TKOFF_RPM_MAX': 3,
        })
        self.test_takeoff_check_mode("AUTO", force_disarm=True)
        self.context_pop()

    def PlaneWindFailsafe(self):
        '''test the plane-wind-failsafe.lua example script'''
        self.install_lua_coverage_context()
        # the script's 1Hz (simulated) callbacks execute on the
        # wall-scheduled scripting thread; on a loaded machine at
        # unlimited speedup whole warning cycles go missing:
        #     Failed to receive text: wind warning at
        self.context_set_speedup(10)
        self.install_example_script_context("plane-wind-failsafe.lua")
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SIM_WIND_DIR": 180,
        })
        self.reboot_sitl()

        self.takeoff(30, 'QLOITER')
        self.change_mode('LOITER')

        self.context_push()
        # EKF3 wind estimation is significantly less accurate than DCM
        # across the full wind speed range; use DCM for reliable estimates
        self.set_parameter('AHRS_EKF_TYPE', 1)

        self.start_subtest("No warning when wind is below warn threshold")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameter('SIM_WIND_SPD', 3)
        # The script runs every 1 simulated second; wait 30s to give it
        # enough iterations to detect any spurious warning
        self.delay_sim_time(30, reason="wind script to check threshold")
        if self.statustext_in_collections("Wind warning"):
            raise NotAchievedException("Got unexpected wind warning with wind=3m/s")
        if self.statustext_in_collections("Wind failsafe"):
            raise NotAchievedException("Got unexpected wind failsafe with wind=3m/s")
        self.context_pop()

        # Allow the EKF to converge at warning-level wind before exercising the
        # warning threshold; EKF wind estimation requires sustained fixed-wing flight
        # the DCM estimate substantially undershoots the true wind:
        # 13m/s true was estimated at 10.02-10.12, a whisker above the
        # script's 10m/s warn threshold, and on a loaded machine a dip
        # below silenced the warnings mid-subtest.  16m/s true puts the
        # estimate mid-way between the warn (10) and failsafe (15)
        # thresholds.
        self.set_parameter('SIM_WIND_SPD', 16)
        self.delay_sim_time(200, reason="EKF wind estimation to converge")

        self.start_subtest("Warning repeated approximately every 15 seconds, no failsafe")
        self.context_push()
        self.context_collect('STATUSTEXT')
        t_last = None
        for i in range(3):
            self.wait_statustext("Wind warning at", timeout=30)
            t_now = self.get_sim_time()
            if t_last is not None:
                interval = t_now - t_last
                if interval < 10 or interval > 25:
                    raise NotAchievedException(
                        "Warning interval %.1fs, expected ~15s" % interval
                    )
            t_last = t_now
        if self.statustext_in_collections("Wind failsafe"):
            raise NotAchievedException("Got failsafe while wind in warning-only range")
        self.context_pop()

        self.start_subtest("Failsafe and RTL when wind exceeds failsafe_speed")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameter('SIM_WIND_SPD', 25)
        self.wait_statustext("Wind failsafe at", check_context=True, timeout=120)
        self.wait_mode('RTL', timeout=10)
        self.context_pop()

        self.start_subtest("Script is one-shot and stops after triggering failsafe")
        self.context_push()
        self.context_collect('STATUSTEXT')
        # SIM_WIND_SPD is 14 (restored by failsafe context_pop), in warning range;
        # wait more than one interval (15s) to confirm the script has stopped
        self.delay_sim_time(35, reason="wind script to confirm stopped")
        if self.statustext_in_collections("Wind warning"):
            raise NotAchievedException("Wind warning received after script should have exited")
        if self.statustext_in_collections("Wind failsafe"):
            raise NotAchievedException("Wind failsafe received after script should have exited")
        self.context_pop()

        self.context_pop()

        # land, which is only here to disarm the vehicle: nothing above
        # asks for a particular landing.  QLAND descends where the vehicle
        # is; QRTL first has to stop at home, and it enters that from
        # whatever groundspeed the vehicle has - which in this test's wind
        # is decided by which way it happens to be pointing.  Measured
        # entries ran from 8.7m/s heading upwind to 43.9m/s heading
        # downwind, and that last asked for 482m of stopping distance with
        # 110m left to run: it does not finish inside the budget below.
        self.change_mode('QLAND')

        self.wait_altitude(-5, 1, relative=True, timeout=60)
        self.wait_disarmed(timeout=60)
        self.zero_throttle()

        self.lua_coverage_report(self.script_example_source_path("plane-wind-failsafe.lua"))

    def HighServoFunctionDefault(self):
        '''check that stale constructor set_default() is purged when param_overrides are loaded'''
        k_motor1 = 33

        defaults_file = tempfile.NamedTemporaryFile(mode='w', delete=False)
        defaults_file.write("SERVO_32_ENABLE 1\n")
        defaults_file.write("SERVO17_FUNCTION %d\n" % k_motor1)
        defaults_file.close()

        # wipe: a defaults file only supplies parameters which are not
        # already saved, so anything an earlier test stored for
        # SERVO17_FUNCTION would win over the default under test
        self.customise_SITL_commandline([], defaults_filepath=defaults_file.name, wipe=True)
        self.assert_parameter_values({"SERVO17_FUNCTION": k_motor1})

        data, _ = self.ftp_burst_read("@PARAM/param.pck?withdefaults=1")

        pdata = MavFTP.ftp_param_decode(bytes(data))
        if pdata is None:
            raise NotAchievedException("param.pck failed to decode")
        if pdata.defaults is None:
            raise NotAchievedException("param.pck has no defaults")

        defaults = {name.decode('utf-8'): value for (name, value, ptype) in pdata.defaults}

        if "SERVO17_FUNCTION" not in defaults:
            raise NotAchievedException("SERVO17_FUNCTION not found in param defaults")

        got = defaults["SERVO17_FUNCTION"]
        if got != k_motor1:
            raise NotAchievedException(
                f"SERVO17_FUNCTION default: expected {k_motor1} got {got}"
            )

    def AHRSSwitchBackendResets(self):
        '''vehicle must not move or rotate when the active AHRS estimator changes to a divergent backend'''
        # fly on the SIM backend, which reports truth, while DCM's
        # estimates are made to diverge on all axes: a mis-oriented
        # compass corrupts its yaw, a GPS glitch its position and baro
        # drift its altitude.  Neither backend supplies reset
        # timestamps, so before AHRS kept reset counts a switch
        # between them was undetectable and the attitude and position
        # controllers chased their now-stale targets.
        self.set_parameter("AHRS_EKF_TYPE", 10)
        self.reboot_sitl()

        self.takeoff(20, mode='QLOITER')

        self.progress("Diverging DCM estimates from truth on all axes")
        self.set_parameters({
            "COMPASS_ORIENT": 1,        # yaw 45 degrees; corrupts DCM yaw
            "SIM_GPS1_GLTCH_X": 0.0003,  # ~33m north; corrupts DCM position
            "SIM_BARO_DRIFT": -0.3,     # corrupts DCM altitude
        })
        self.delay_sim_time(60, reason="allow DCM estimates to diverge")
        # baro drift accumulates in the simulator, so zeroing the rate
        # freezes the accumulated offset:
        self.set_parameter("SIM_BARO_DRIFT", 0)
        self.delay_sim_time(5, reason="let things settle")

        truth_yaw_deg = math.degrees(self.assert_receive_message('SIMSTATE').yaw)
        truth_loc = self.get_location('SIMSTATE')
        truth_alt = self.get_altitude(altitude_source='SIM_STATE.alt')

        self.context_collect('STATUSTEXT')
        self.progress("Switching active estimator from SIM to DCM")
        self.set_parameter("AHRS_EKF_TYPE", 0)
        self.wait_statustext("AHRS: DCM active", check_context=True, timeout=10)

        # ensure the switch really implied resets on each axis, else
        # this test is vacuous:
        yaw_divergence = self.heading_delta(self.get_heading(), truth_yaw_deg)
        ne_divergence = self.get_distance(self.get_location(), truth_loc)
        alt_divergence = abs(self.get_altitude(altitude_source='GLOBAL_POSITION_INT.alt') - truth_alt)
        self.progress(f"divergences: yaw={yaw_divergence:.1f}deg NE={ne_divergence:.1f}m alt={alt_divergence:.1f}m")
        if yaw_divergence < 20:
            raise PreconditionFailedException(f"yaw estimates did not diverge ({yaw_divergence:.1f}deg)")
        if ne_divergence < 15:
            raise PreconditionFailedException(f"NE estimates did not diverge ({ne_divergence:.1f}m)")
        if alt_divergence < 8:
            raise PreconditionFailedException(f"altitude estimates did not diverge ({alt_divergence:.1f}m)")

        # the vehicle must stay physically put on all axes; unhandled
        # resets rotate the vehicle to chase its stale yaw target and
        # leave it displaced by the position controller error limits:
        rotated = 0
        moved_ne = 0
        moved_alt = 0
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 20:
            rotated = self.heading_delta(math.degrees(self.assert_receive_message('SIMSTATE').yaw), truth_yaw_deg)
            moved_ne = self.get_distance(truth_loc, self.get_location('SIMSTATE'))
            moved_alt = abs(self.get_altitude(altitude_source='SIM_STATE.alt') - truth_alt)
            self.progress(f"rotated={rotated:.1f}deg moved_ne={moved_ne:.1f}m moved_alt={moved_alt:.1f}m")
            if rotated > 20:
                raise NotAchievedException(f"Vehicle rotated {rotated:.1f}deg after estimator switch")
            if moved_ne > 8:
                raise NotAchievedException(f"Vehicle lurched {moved_ne:.1f}m horizontally after estimator switch")
            if moved_alt > 5:
                raise NotAchievedException(f"Vehicle lurched {moved_alt:.1f}m vertically after estimator switch")
        if rotated > 10:
            raise NotAchievedException(f"Vehicle heading displaced {rotated:.1f}deg by estimator switch")
        if moved_ne > 3:
            raise NotAchievedException(f"Vehicle displaced {moved_ne:.1f}m horizontally by estimator switch")
        if moved_alt > 1.5:
            raise NotAchievedException(f"Vehicle displaced {moved_alt:.1f}m vertically by estimator switch")
        self.progress("Vehicle stayed put across estimator switch")

        # return to sane estimates before coming home:
        self.set_parameters({
            "COMPASS_ORIENT": 0,
            "SIM_GPS1_GLTCH_X": 0,
            "AHRS_EKF_TYPE": 10,
        })
        self.do_RTL()

        # SIM_BARO_DRIFT is a rate: zeroing it stops the offset it has
        # accumulated from growing but leaves it in place for the life
        # of the SITL process, and no parameter records it, so a
        # context revert cannot undo it.  Recalibrating the barometer
        # moves the ground reference but leaves the EKF to absorb the
        # resulting step over several seconds, during which the next
        # test can arm and take home from a height still being
        # corrected.  Reboot instead: it discards the simulator and
        # filter state together, with no transient to race.
        self.reboot_sitl()

    def TECSThrSpikeOnModeChange(self):
        ''' Regression test for issue #33871. '''

        # The bug only affects vectored tiltrotors.
        self.customise_SITL_commandline(
            [],
            model="quadplane-tilthvec",
            wipe=True,
        )

        # Turn off throttle slew limit
        self.set_parameter("THR_SLEWRATE", 0)

        # Take off and transition to fixed-wing flight.
        self.takeoff(25, mode='QHOVER', timeout=120)
        self.context_collect('STATUSTEXT')
        self.change_mode('FBWA')
        self.set_rc(3, 2000)
        self.wait_statustext('Transition FW done', timeout=60)

        # Add hook to check throttle level
        class DetectThrottleSpike(vehicle_test_suite.TestSuite.MessageHook):
            '''Checks for spikes in throttle output'''
            def __init__(self, suite):
                super(DetectThrottleSpike, self).__init__(suite)
                self.num_samples = 0

            def hook_removed(self):
                if self.num_samples == 0:
                    raise NotAchievedException("Did not get SERVO_OUTPUT_RAW")

            def process(self, mav, m):
                if m.get_type() != 'SERVO_OUTPUT_RAW':
                    return

                self.num_samples += 1
                if m.servo3_raw > 1750:
                    raise NotAchievedException("Throttle spike (%u)" % (m.servo3_raw))

        self.set_message_rate_hz('SERVO_OUTPUT_RAW', 200)

        # Lower the throttle and let it settle *before* arming the hook.
        # The transition above needed full throttle stick and the hook
        # fires on anything over 1750, so a SERVO_OUTPUT_RAW sampled
        # between arming it and lowering the stick reports the pilot's
        # own 2000 as a spike - which is exactly the value a failing run
        # reported.  The window is a framework round trip, so how much
        # simulated time it covers grows with the achieved speedup.
        self.set_rc(3, 1000)
        self.delay_sim_time(1, reason="Allow vehicle to stabilize at low throttle")

        # Install a hook to check for throttle spike.  The spike under
        # test is TECS's on the change into CRUISE, so the hook has to be
        # armed across that - but not before.
        self.context_push()
        self.install_message_hook_context(DetectThrottleSpike(self))

        # Fly in CRUISE so TECS runs and _throttle_dem converges toward 80%
        # (TRIM_THROTTLE feed-forward keeps _throttle_dem well above 40%).
        self.change_mode('CRUISE')

        self.delay_sim_time(5, reason="Check throttle output")
        self.context_pop()

        # the tilted rotors see axial inflow in forward flight, so the
        # vehicle may be too close to home for a fixed-wing approach
        # and fly back in VTOL flight; allow longer than do_RTL does
        self.change_mode('QRTL')
        self.wait_disarmed(timeout=100)
        self.zero_throttle()

    def CircuitStatusScript(self):
        '''test CircuitStatus lua driver against a CAN periph'''
        self.context_collect('STATUSTEXT')

        self.install_driver_script_context("CircuitStatus.lua")

        # CAN_P1_DRIVER=1 is needed so plane publishes the SITL multicast
        # sim state the periph blocks on at boot. BATT_MONITOR=8
        # (DroneCAN) gives a reference monitor fed by BatteryInfo from
        # the same periph battery the CircuitStatus messages come from.
        self.set_parameters({
            "SCR_ENABLE": 1,
            "CAN_P1_DRIVER": 1,
            "BATT_MONITOR": 8,  # DroneCAN
            "BATT2_MONITOR": 29,  # scripting
            "BATT3_MONITOR": 29,  # scripting
        })
        self.restart_SITL_frame('quadplane-can', customisations=[])

        # first boot of the script creates DCS_NUM_CIRCUITS; setting it
        # and rebooting creates the per-circuit parameters
        self.set_parameters({
            "DCS_NUM_CIRCUITS": 2,
        })
        self.reboot_sitl()
        self.wait_statustext("CircuitStatus: loaded 2 circuits", check_context=True, timeout=60)

        # per-circuit parameters are polled at runtime, so no further
        # reboot is needed. The SITL periph sends a circuit per battery
        # backend with circuit_id of instance+1; map its first battery
        # to both scripting monitors
        self.set_parameters({
            "DCS1_CIRCUIT_ID": 1,
            "DCS1_BATT_IDX": 2,
            "DCS2_CIRCUIT_ID": 1,
            "DCS2_BATT_IDX": 3,
        })

        # the scripting monitors should match the DroneCAN reference
        # monitor, with tolerance for float16 quantisation and sampling
        # time differences. SYS_STATUS gives the pack voltage of the
        # reference monitor; BATTERY_STATUS voltages[] of the DroneCAN
        # monitor holds per-cell voltages so is not comparable.
        #
        # The reference values move while we watch - the simulated
        # battery's current drifted from 8.5A to 10.75A during one
        # loaded run - so comparing against a single SYS_STATUS
        # snapshot fails whenever the wait takes any real time: track
        # the reference live and pass when a scripting reading agrees
        # with a recent reference reading.
        self.set_message_rate_hz('BATTERY_STATUS', 10)
        for instance in 1, 2:
            for field, ref_field, epsilon in [
                    ("voltages[0]", "voltage_battery", 100),
                    ("current_battery", "current_battery", 25),
            ]:
                tstart = self.get_sim_time()
                ref = None
                last_pair = None
                while True:
                    if self.get_sim_time_cached() - tstart > 60:
                        raise NotAchievedException(
                            "BATTERY_STATUS.%s (instance %u) never matched "
                            "SYS_STATUS.%s (last %s)" %
                            (field, instance, ref_field, last_pair))
                    m = self.assert_receive_message(['SYS_STATUS', 'BATTERY_STATUS'])
                    if m.get_type() == 'SYS_STATUS':
                        ref = getattr(m, ref_field)
                        continue
                    if m.id != instance or ref is None:
                        continue
                    value = getattr(m, field.rstrip(']').split('[')[0])
                    if '[' in field:
                        value = value[int(field.split('[')[1].rstrip(']'))]
                    last_pair = (value, ref)
                    if abs(value - ref) <= epsilon:
                        self.progress("%s instance %u matches reference (%s ~ %s)" %
                                      (field, instance, value, ref))
                        break

    def RTLPauseTime(self):
        '''test Q_RTL_PAUSE_TIME - pause above landing point before descent'''

        def fly_to_fw_and_away():
            '''take off in VTOL, transition to FW and fly 400m+ from home'''
            self.zero_throttle()
            self.takeoff(15, 'QHOVER')
            self.change_mode("FBWA")
            self.set_rc(3, 1900)
            self.wait_distance_to_home(400, 1000, timeout=60)
            self.set_rc(3, 1500)

        # Sub-test 1: Q_RTL_PAUSE_TIME=0 should skip the loiter phase entirely
        self.progress("Testing Q_RTL_PAUSE_TIME=0 - no loiter expected")
        self.context_push()
        self.set_parameter('Q_RTL_PAUSE_TIME', 0)
        fly_to_fw_and_away()
        self.context_collect('STATUSTEXT')
        self.change_mode('QRTL')
        self.wait_statustext('Land descend started', timeout=120)
        if self.statustext_in_collections('Land pause started'):
            raise NotAchievedException(
                "Got unexpected 'Land pause started' with Q_RTL_PAUSE_TIME=0")
        self.wait_disarmed(timeout=120)
        self.context_pop()

        # Sub-test 2: Q_RTL_PAUSE_TIME=5 should delay descent by ~5 seconds
        loiter_time_s = 5
        tolerance_s = 0.5
        self.progress("Testing Q_RTL_PAUSE_TIME=%d - loiter expected" % loiter_time_s)
        self.context_push()
        self.set_parameter('Q_RTL_PAUSE_TIME', loiter_time_s)
        fly_to_fw_and_away()
        self.change_mode('QRTL')
        self.wait_statustext('Land pause started', timeout=120)
        t_loiter_start = self.get_sim_time_cached()
        self.wait_statustext('Land descend started', timeout=60)
        t_descend_start = self.get_sim_time_cached()
        delta = t_descend_start - t_loiter_start
        self.progress("Loiter lasted %.1fs (expected %.1fs)" % (delta, loiter_time_s))
        if abs(delta - loiter_time_s) > tolerance_s:
            raise NotAchievedException(
                "Loiter duration incorrect: got %.1fs expected %.1fs" %
                (delta, loiter_time_s))
        self.wait_disarmed(timeout=120)
        self.context_pop()

    def VTOLLandGoAround(self):
        '''test MAV_CMD_DO_GO_AROUND is rejected early in a VTOL landing but
        accepted once paused or descending'''
        # Enable pause phase so it can also be checked
        self.set_parameter('Q_RTL_PAUSE_TIME', 10)

        # takeoff, fly out to the waypoint then approach a landing point back
        # near home, giving a full VTOL land approach. The DO_JUMP
        # returns us to the waypoint after each aborted landing so we can test
        # a go-around in several phases within a single flight.
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 20),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 700, 0, 40),
            # Small offset so its not converted into "land at current location"
            (mavutil.mavlink.MAV_CMD_NAV_VTOL_LAND, 0.1, 0, 0),
            # jump back to the waypoint forever
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_JUMP,
                p1=2,
                p2=-1,
            ),
        ])

        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()

        def go_around(want_result):
            self.run_cmd(mavutil.mavlink.MAV_CMD_DO_GO_AROUND, want_result=want_result)

        # First landing attempt: the go-around should be rejected in the
        # approach and position phases, but accepted once we start the loiter
        # pause (before the abort_landing pause handling this was rejected).
        self.start_subtest("Go-around rejected during approach")
        self.wait_statustext('VTOL approach', timeout=180)
        go_around(mavutil.mavlink.MAV_RESULT_FAILED)

        self.start_subtest("Go-around rejected during position2")
        self.wait_statustext('VTOL position2 started', timeout=90)
        go_around(mavutil.mavlink.MAV_RESULT_FAILED)

        self.start_subtest("Go-around accepted during loiter pause")
        self.wait_statustext('Land pause started', timeout=60)
        go_around(mavutil.mavlink.MAV_RESULT_ACCEPTED)
        # the abort continues the mission (DO_JUMP) back to the waypoint
        self.wait_current_waypoint(2, timeout=30)

        # Second landing attempt: let the pause expire and abort the descent
        self.start_subtest("Go-around accepted during descent")
        self.wait_statustext('Land descend started', timeout=180)
        go_around(mavutil.mavlink.MAV_RESULT_ACCEPTED)
        self.wait_current_waypoint(2, timeout=30)

        # Third landing attempt: let it land for real
        self.start_subtest("Landing completes when not aborted")
        self.wait_disarmed(timeout=300)

    def AVAILABLE_MODES(self):
        '''check AVAILABLE_MODES lists QuadPlane's modes'''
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
            17: "QStabilize",
            18: "QHover",
            19: "QLoiter",
            20: "QLand",
            21: "QRTL",
            22: "QAutotune",
            23: "QAcro",
            24: "Thermal",
            25: "Loiter to QLand",
            26: "Autoland",
            27: "Glide",
        }
        initialising = self.get_mode_from_mode_mapping("INITIALISING")
        self.assert_available_modes(expected_modes, not_user_selectable=[initialising])

        self.start_subtest("VTOL modes blocked by FLTMODE_GCSBLOCK are not user-selectable")
        qhover = self.get_mode_from_mode_mapping("QHOVER")
        qloiter = self.get_mode_from_mode_mapping("QLOITER")
        self.set_parameter("FLTMODE_GCSBLOCK", (1 << 16) | (1 << 17))  # QHOVER and QLOITER
        modes = self.assert_available_modes(expected_modes, not_user_selectable=[initialising, qhover, qloiter])

        self.start_subtest("request a VTOL mode by index")
        index = len(modes)
        single = self.request_available_modes(index=index)
        if list(single.keys()) != [index] or single[index].custom_mode != modes[index].custom_mode:
            raise NotAchievedException(f"Did not get mode_index {index} ({modes[index].mode_name})")

    def ATTITUDE_TARGET(self):
        '''check ATTITUDE_TARGET reports the VTOL attitude controller's target'''
        self.context_set_message_rate_hz('ATTITUDE_TARGET', 10)
        self.context_set_message_rate_hz('EXTENDED_SYS_STATE', 10)

        self.start_subtest("not sent when the VTOL attitude controller is not running")
        self.change_mode('FBWA')
        self.assert_not_receive_message('ATTITUDE_TARGET', timeout=2)

        self.takeoff(20, mode='QHOVER')

        self.start_subtest("target follows pilot roll input")
        self.set_rc(1, 1700)
        self.delay_sim_time(5, reason="vehicle to reach commanded roll")
        m = self.assert_receive_message('ATTITUDE_TARGET', verbose=True)
        attitude = self.assert_receive_message('ATTITUDE', verbose=True)
        self.set_rc(1, 1500)
        if m.type_mask != 0:
            raise NotAchievedException(f"Want type_mask=0 got {m.type_mask}")
        if not 0 <= m.thrust <= 1:
            raise NotAchievedException(f"thrust {m.thrust} out of range")
        (target_roll, target_pitch, target_yaw) = quaternion.Quaternion(m.q).euler
        if math.degrees(target_roll) < 10:
            raise NotAchievedException(f"Expected a positive roll target got {math.degrees(target_roll)}")
        if abs(math.degrees(target_roll - attitude.roll)) > 5:
            raise NotAchievedException(
                f"Roll target {math.degrees(target_roll)} far from roll {math.degrees(attitude.roll)}")

        self.start_subtest("target yaw leads the vehicle's yaw")
        # slow the yaw response so the yaw target runs well ahead of the vehicle:
        yaw_gains = self.get_parameters(["Q_A_RAT_YAW_P", "Q_A_RAT_YAW_I"])
        self.set_parameters({name: value * 0.1 for name, value in yaw_gains.items()})
        self.set_rc(4, 2000)
        self.delay_sim_time(2, reason="yaw target to run ahead")
        frame = self.get_messages_frame(['ATTITUDE_TARGET', 'ATTITUDE'], timeout=10)
        self.set_rc(4, 1500)
        target_yaw = math.degrees(quaternion.Quaternion(frame['ATTITUDE_TARGET'].q).euler[2])
        yaw = math.degrees(frame['ATTITUDE'].yaw)
        lead = (target_yaw - yaw + 180) % 360 - 180
        self.progress(f"yaw target {target_yaw:.1f} yaw {yaw:.1f} lead {lead:.1f}")
        if lead < 10:
            raise NotAchievedException(f"Yaw target is not ahead of the vehicle's yaw (lead={lead:.1f})")
        self.set_parameters(yaw_gains)
        self.delay_sim_time(5, reason="yaw to settle")

        self.start_subtest("not sent in fixed-wing flight")
        self.change_mode('FBWA')
        self.set_rc(3, 1900)
        self.wait_extended_sys_state(
            mavutil.mavlink.MAV_VTOL_STATE_FW,
            mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
            timeout=60,
        )
        self.delay_sim_time(2, reason="messages sent during the transition to arrive")
        self.drain_mav()
        self.assert_not_receive_message('ATTITUDE_TARGET', timeout=2)
        self.set_rc(3, 1500)

        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

    def PID_TUNING_VTOL(self):
        '''check PID_TUNING is sent from the VTOL controllers in VTOL modes'''
        self.set_parameter("GCS_PID_MASK", 1 | 2 | 4 | 32)  # roll, pitch, yaw, accz
        self.context_set_message_rate_hz('EXTENDED_SYS_STATE', 10)
        fixed_wing_axes = set([
            mavutil.mavlink.PID_TUNING_ROLL,
            mavutil.mavlink.PID_TUNING_PITCH,
            mavutil.mavlink.PID_TUNING_YAW,
        ])
        vtol_axes = fixed_wing_axes | set([mavutil.mavlink.PID_TUNING_ACCZ])

        self.takeoff(20, mode='QHOVER')
        axes = self.received_pid_tuning_axes()
        if axes != vtol_axes:
            raise NotAchievedException(f"QHOVER: want axes {sorted(vtol_axes)} got {sorted(axes)}")

        # the VTOL rate controllers report the vehicle's body rate, in
        # radians/second, as "achieved"; the fixed-wing controllers
        # would report something else.  Slowing the rate controller
        # separates "desired" from "achieved" so the two can't be
        # confused.  ATTITUDE and PID_TUNING are streamed
        # independently, so compare each PID_TUNING against the body
        # rates in the ATTITUDE messages either side of it:
        self.context_set_message_rate_hz('PID_TUNING', 20)
        self.context_set_message_rate_hz('ATTITUDE', 50)
        for axis, rate_field, channel, gain_prefix in [
                (mavutil.mavlink.PID_TUNING_ROLL, 'rollspeed', 1, 'Q_A_RAT_RLL_'),
                (mavutil.mavlink.PID_TUNING_PITCH, 'pitchspeed', 2, 'Q_A_RAT_PIT_'),
                (mavutil.mavlink.PID_TUNING_YAW, 'yawspeed', 4, 'Q_A_RAT_YAW_'),
        ]:
            self.start_subtest(f"PID_TUNING axis {axis} is the VTOL rate controller")
            gains = self.get_parameters([gain_prefix + g for g in ('P', 'I', 'D')])
            rates = []
            pid_samples = []  # (desired, achieved, index of the following entry in rates)

            def collect(mav, m):
                if m.get_type() == 'ATTITUDE':
                    rates.append(getattr(m, rate_field))
                elif m.get_type() == 'PID_TUNING' and m.axis == axis:
                    pid_samples.append((m.desired, m.achieved, len(rates)))

            self.set_parameters({name: value * 0.25 for name, value in gains.items()})
            self.context_push()
            try:
                self.install_message_hook_context(collect)
                self.set_rc(channel, 1900)
                self.delay_sim_time(1, reason="vehicle to rotate")
                self.set_rc(channel, 1500)
                self.delay_sim_time(2, reason="vehicle to settle")
            finally:
                self.context_pop()
                self.set_parameters(gains)

            samples = []  # (desired, achieved, lower rate, upper rate)
            for (desired, achieved, following) in pid_samples:
                if following == 0 or following >= len(rates):
                    continue
                lower = min(rates[following-1], rates[following])
                upper = max(rates[following-1], rates[following])
                if max(abs(lower), abs(upper)) > 0.5:
                    samples.append((desired, achieved, lower, upper))

            def distance_outside(value, lower, upper):
                return max(lower - value, value - upper, 0)

            self.progress(f"(desired, achieved, rate range) samples: {samples}")
            if len(samples) < 5:
                raise NotAchievedException(f"Vehicle did not rotate on axis {axis}")
            matching = [s for s in samples if distance_outside(s[1], s[2], s[3]) < 0.05]
            if len(matching) < 0.9 * len(samples):
                raise NotAchievedException(f"PID_TUNING axis {axis} achieved does not follow the body rate")
            separated = [s for s in matching if distance_outside(s[0], s[2], s[3]) > 0.3]
            if len(separated) < 3:
                raise NotAchievedException(f"PID_TUNING axis {axis} desired was never distinct from the body rate")
            self.delay_sim_time(2, reason="vehicle to settle")

        self.change_mode('FBWA')
        self.set_rc(3, 1900)
        self.wait_extended_sys_state(
            mavutil.mavlink.MAV_VTOL_STATE_FW,
            mavutil.mavlink.MAV_LANDED_STATE_IN_AIR,
            timeout=60,
        )
        axes = self.received_pid_tuning_axes()
        if axes != fixed_wing_axes:
            raise NotAchievedException(f"FBWA: want axes {sorted(fixed_wing_axes)} got {sorted(axes)}")
        self.set_rc(3, 1500)

        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

    def HIGH_LATENCY2_VTOL(self):
        '''check HIGH_LATENCY2 navigation targets in VTOL modes'''
        self.takeoff(60, mode='QHOVER', timeout=60)
        self.change_mode('QLOITER')
        self.delay_sim_time(5, reason="vehicle to settle")

        self.start_subtest("target_heading is the attitude controller's yaw target")
        # slow the yaw response so the yaw target runs well ahead of the vehicle:
        yaw_gains = self.get_parameters(["Q_A_RAT_YAW_P", "Q_A_RAT_YAW_I"])
        self.set_parameters({name: value * 0.1 for name, value in yaw_gains.items()})
        self.set_rc(4, 2000)
        tstart = self.get_sim_time()
        skipped_for_skew = 0
        while True:
            if self.get_sim_time_cached() - tstart > 60:
                raise NotAchievedException(
                    "Did not get a yaw target well ahead of the vehicle's yaw "
                    "(%u frame(s) skipped as not simultaneous)" % skipped_for_skew)
            frame = self.get_messages_frame(['HIGH_LATENCY2', 'ATTITUDE_TARGET', 'ATTITUDE'], timeout=10)
            # the yaw target is slewing hard here by design, so the two
            # samples have to be simultaneous for the comparison below to
            # mean anything.  get_messages_frame polls in the order given,
            # so HIGH_LATENCY2 is sampled first and reads low by the gap
            # times the slew rate - which on a loaded machine is degrees,
            # on top of the 0-2 degrees this field loses to its deg/2
            # truncation.  Both fields are AP_HAL::millis().  The budget
            # comes out of the 5 degree tolerance below: truncation can
            # take 2 of it, leaving 3 for the skew, and the target has been
            # measured slewing at up to 76 deg/s - so 20ms, which costs 2
            # degrees even at 100 deg/s.  Simultaneous frames are the
            # normal case; on an idle machine the gap measures 0ms.
            skew_ms = abs(frame['HIGH_LATENCY2'].timestamp -
                          frame['ATTITUDE_TARGET'].time_boot_ms)
            if skew_ms > 20:
                self.progress("frame samples %ums apart; not comparable" % skew_ms)
                skipped_for_skew += 1
                continue
            target_yaw = math.degrees(quaternion.Quaternion(frame['ATTITUDE_TARGET'].q).euler[2]) % 360
            yaw = math.degrees(frame['ATTITUDE'].yaw) % 360
            # yaw targets beyond 180 degrees are negative in the
            # controller and are not reported correctly, so stay below:
            if not 20 < target_yaw < 160 or self.heading_delta(target_yaw, yaw) < 15:
                continue
            # target_heading is in units of 2 degrees:
            target_heading = frame['HIGH_LATENCY2'].target_heading * 2
            self.progress(f"target_heading={target_heading} yaw target={target_yaw:.1f} yaw={yaw:.1f}")
            if self.heading_delta(target_heading, target_yaw) > 5:
                raise NotAchievedException(f"target_heading {target_heading} is not the yaw target {target_yaw:.1f}")
            break
        self.set_rc(4, 1500)
        self.set_parameters(yaw_gains)

        self.start_subtest("target_altitude is the position controller's altitude target")
        # without enough lift the vehicle sinks below its altitude target:
        self.set_parameters({
            "SIM_ENGINE_FAIL": 0xF0,  # VTOL motors, servos 5 to 8
            "SIM_ENGINE_MUL": 0.4,
        })
        tstart = self.get_sim_time()
        while True:
            if self.get_sim_time_cached() - tstart > 30:
                raise NotAchievedException("Did not get an altitude target well above the vehicle")
            frame = self.get_messages_frame(['HIGH_LATENCY2', 'GLOBAL_POSITION_INT', 'NAV_CONTROLLER_OUTPUT'], timeout=10)
            alt_error = frame['NAV_CONTROLLER_OUTPUT'].alt_error
            if alt_error < 1.8:
                continue
            want_altitude = frame['GLOBAL_POSITION_INT'].alt * 0.001 + alt_error
            target_altitude = frame['HIGH_LATENCY2'].target_altitude
            self.progress(f"target_altitude={target_altitude} want={want_altitude:.2f} alt_error={alt_error:.2f}")
            # target_altitude is truncated to whole metres:
            if not -0.5 < want_altitude - target_altitude < 1.5:
                raise NotAchievedException(f"target_altitude {target_altitude} is not the altitude target {want_altitude:.2f}")
            break
        self.set_parameter("SIM_ENGINE_MUL", 1)

        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

    def VTOLCommandRejections(self):
        '''check QuadPlane refuses VTOL commands it cannot act on'''
        FAILED = mavutil.mavlink.MAV_RESULT_FAILED
        UNSUPPORTED_FRAME = mavutil.mavlink.MAV_RESULT_COMMAND_UNSUPPORTED_MAV_FRAME

        self.change_mode('GUIDED')
        self.wait_ready_to_arm()

        self.start_subtest("NAV_TAKEOFF in a frame other than MAV_FRAME_LOCAL_OFFSET_NED")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            p7=10,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            want_result=UNSUPPORTED_FRAME,
        )

        self.start_subtest("NAV_TAKEOFF while disarmed")
        self.run_cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=10, want_result=FAILED)

        self.start_subtest("NAV_TAKEOFF outside GUIDED")
        self.change_mode('QHOVER')
        self.arm_vehicle()
        self.run_cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=10, want_result=FAILED)
        self.disarm_vehicle()

        self.start_subtest("NAV_TAKEOFF as COMMAND_INT")
        self.change_mode('GUIDED')
        self.arm_vehicle()
        takeoff_alt = 10
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            p7=-takeoff_alt,  # down is positive
            frame=mavutil.mavlink.MAV_FRAME_LOCAL_OFFSET_NED,
        )
        self.wait_altitude(takeoff_alt-1, takeoff_alt+1, relative=True, minimum_duration=5, timeout=60)

        self.start_subtest("NAV_TAKEOFF while flying")
        self.run_cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=20, want_result=FAILED)

        self.start_subtest("DO_VTOL_TRANSITION outside AUTO")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION,
            p1=mavutil.mavlink.MAV_VTOL_STATE_FW,
            want_result=FAILED,
        )

        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

    def LANDING_TARGET(self):
        '''VTOL precision landing on a target reported by LANDING_TARGET'''
        self.install_applet_script_context("plane_precland.lua")
        self.set_parameters({
            "SCR_ENABLE": 1,
            "PLND_ENABLED": 1,
            "PLND_TYPE": 1,  # MAVLink
        })
        self.reboot_sitl()
        self.context_collect('STATUSTEXT')
        self.scripting_restart()
        self.wait_text("PLND: Loaded", check_context=True)
        self.wait_ready_to_arm()

        def send_landing_target(frame, angle_x, angle_y, distance):
            self.mav.mav.landing_target_send(
                0, # time_usec
                1, # target_num
                frame,
                angle_x,
                angle_y,
                distance,
                0.01, # size_x
                0.01, # size_y
            )

        self.start_subtest("frames other than BODY_FRD and LOCAL_FRD are refused")
        send_landing_target(mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0, 0, 10)
        self.wait_statustext("Plnd: Frame not supported", check_context=True)

        takeoff_loc = self.get_location()
        target = self.offset_location_ne(takeoff_loc, 20, 0)

        def report_target(mav, m):
            if m.get_type() != 'GLOBAL_POSITION_INT':
                return
            attitude = self.mav.messages.get('ATTITUDE')
            if attitude is None:
                return
            down = m.relative_alt * 0.001
            if down < 1:
                return
            here = Location.latlon_only(m.lat * 1e-7, m.lon * 1e-7)
            distance_ne = self.get_distance(here, target)
            bearing = math.radians(self.get_bearing(here, target))
            north = distance_ne * math.cos(bearing)
            east = distance_ne * math.sin(bearing)
            # rotate into a yaw-aligned forward-right-down frame:
            yaw = attitude.yaw
            forward = north * math.cos(yaw) + east * math.sin(yaw)
            right = -north * math.sin(yaw) + east * math.cos(yaw)
            send_landing_target(
                mavutil.mavlink.MAV_FRAME_LOCAL_FRD,
                math.atan2(right, down),
                -math.atan2(forward, down),
                math.sqrt(forward*forward + right*right + down*down),
            )

        self.context_set_message_rate_hz('GLOBAL_POSITION_INT', 10)
        self.change_mode("GUIDED")
        self.arm_vehicle()
        self.user_takeoff(alt_min=30)
        self.install_message_hook_context(report_target)
        self.wait_text("PrecLand: Target Found", check_context=True, timeout=60)

        # the applet only uses the target while landing:
        self.change_mode("QLAND")
        self.wait_text("PLND: Target Acquired", check_context=True, timeout=60)
        self.wait_disarmed(timeout=180)
        landing_loc = self.get_location()
        error = self.get_distance(target, landing_loc)
        moved = self.get_distance(takeoff_loc, landing_loc)
        self.progress(f"Target error {error:.1f}m, landed {moved:.1f}m from takeoff")
        if error > 2:
            raise NotAchievedException(f"Landed {error:.1f}m from target")

    def BatteryFailsafeLandAUTORefused(self):
        '''battery failsafe Land action falls back to RTL if AUTO is refused'''
        self.set_parameters({
            "BATT_MONITOR": 4,
            "BATT_FS_LOW_ACT": 2,  # Land
        })
        self.reboot_sitl()
        # AUTO is refused while waiting for a takeoff in GUIDED if the
        # mission has no takeoff item:
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 50),
            self.create_MISSION_ITEM_INT(mavutil.mavlink.MAV_CMD_DO_LAND_START),
            (mavutil.mavlink.MAV_CMD_NAV_LAND, 10, 0, 0),
        ])
        for rtl_autoland in 1, 2:
            self.start_subtest(f"RTL_AUTOLAND={rtl_autoland}")
            self.set_parameter("RTL_AUTOLAND", rtl_autoland)
            self.change_mode('GUIDED')
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.context_push()
            self.context_collect('STATUSTEXT')
            self.set_parameter("BATT_LOW_VOLT", 50)
            self.wait_statustext("Takeoff waypoint required", check_context=True)
            # RTL, entered while waiting for a takeoff, lands in place:
            self.wait_mode('QLAND')
            self.context_pop()
            self.wait_disarmed()
            # the battery failsafe latches until reboot
            self.reboot_sitl()

    def QHoverPilotDescentSpeed(self):
        '''check QHOVER full-down stick descends at the fractional Q_PILOT_SPD_DN/UP rate'''
        self.takeoff(40, mode="QHOVER", timeout=60)

        # (Q_PILOT_SPD_DN, Q_PILOT_SPD_UP, expected descent rate in m/s).
        # Q_PILOT_SPD_DN=0 falls back to Q_PILOT_SPD_UP.  The rates are
        # kept below 1 m/s: they used to be truncated to 0, so the
        # vehicle did not descend at all.  Faster rates are not used as
        # the SITL quadplane only descends at about 1.4 m/s at full-down
        # stick.
        for spd_dn, spd_up, want in (0.8, 2.5, 0.8), (0, 0.8, 0.8):
            self.start_subtest(f"Q_PILOT_SPD_DN={spd_dn} Q_PILOT_SPD_UP={spd_up}")
            self.set_parameters({
                "Q_PILOT_SPD_DN": spd_dn,
                "Q_PILOT_SPD_UP": spd_up,
            })
            self.set_rc(3, 1000)
            self.wait_climbrate(-want - 0.2, -want + 0.2, minimum_duration=3, timeout=30)
            self.set_rc(3, 1500)
            self.wait_climbrate(-0.3, 0.3, minimum_duration=1, timeout=30)

        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

    def TiltrotorTransitionYawTarget(self):
        '''check a vectored tiltrotor's yaw target does not jump at the start of a banked transition'''
        # During the forward transition a vectored-yaw tiltrotor holds a
        # yaw target, advanced at the coordinated-turn rate while banked.
        # On the first call of a transition the turn rate used to be
        # integrated over the whole time since the previous transition
        # (or since boot), so the target jumped to an arbitrary heading.
        # The target is logged as ANG.DesYaw.  The size of the jump
        # depends on the hover time, so fly several transitions.
        self.customise_SITL_commandline(
            [],
            model="quadplane-tilthvec",
            wipe=True,
        )
        self.takeoff(40, mode='QHOVER', timeout=120)
        # the log may open while the vehicle is still in its boot mode,
        # FBWA, so only FBWA records from here on are transitions:
        flight_start_us = self.get_sim_time() * 1e6

        fbwa_num = self.get_mode_from_mode_mapping('FBWA')
        for hover_time in 7, 8, 9, 11, 12, 14:
            self.progress("Hovering %us before transition" % hover_time)
            self.delay_sim_time(hover_time, reason="hover before transition")
            # bank right (nav_roll over 10 degrees) and start the transition
            self.set_rc(1, 1750)
            self.change_mode('FBWA')
            self.set_rc(3, 1800)
            self.delay_sim_time(2.5, reason="early part of transition")
            self.set_rc(1, 1500)
            self.set_rc(3, 1500)
            self.change_mode('QHOVER')
            self.wait_altitude(15, 100, relative=True, timeout=30)

        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

        # check ANG.DesYaw stays close to ANG.Yaw for the first 1.5s of
        # each transition
        dfreader = self.dfreader_for_current_onboard_log()
        window_us = 1.5e6
        transitions = []   # [start_us, max_error_deg, samples]
        while True:
            m = dfreader.recv_match(type=['MODE', 'ANG'])
            if m is None:
                break
            if m.get_type() == 'MODE':
                if m.Mode == fbwa_num and m.TimeUS > flight_start_us:
                    transitions.append([m.TimeUS, 0, 0])
                continue
            if not transitions:
                continue
            t = transitions[-1]
            if m.TimeUS - t[0] > window_us:
                continue
            error = abs((m.DesYaw - m.Yaw + 180) % 360 - 180)
            t[1] = max(t[1], error)
            t[2] += 1

        if len(transitions) != 6:
            raise NotAchievedException("Expected 6 transitions in log, got %u" % len(transitions))
        for (start_us, max_error, samples) in transitions:
            self.progress("transition at %.1fs: max DesYaw error %.1f deg over %u ANG samples" %
                          (start_us * 1e-6, max_error, samples))
            if samples == 0:
                raise NotAchievedException("No ANG samples at start of transition at %.1fs" % (start_us * 1e-6))
            if max_error > 20:
                raise NotAchievedException(
                    "Yaw target jumped %.1f deg at start of transition at %.1fs" % (max_error, start_us * 1e-6))

    def TiltrotorVectoringRoll(self):
        '''check tilt-vectoring drives the tilt servos the correct way for roll'''

        # A vectored-yaw tiltrotor uses the tilt servos for both yaw and
        # roll.  Tilting a rotor further forward reduces its vertical
        # thrust, so a right roll demand (right side down) must tilt the
        # left rotor back and the right rotor forward.  That is the
        # opposite of the tilt used for a right yaw demand, where the
        # left rotor goes forward.  Roll is scaled by sin(tilt) and yaw by
        # cos(tilt), so the roll term only shows up at large tilt angles.
        #
        # The vehicle is held on the ground where SITL pins it level with
        # zero body rates, so a stick demand produces a steady rate
        # controller output without the vehicle ever moving.

        # SERVO13 is k_tiltMotorLeft and SERVO12 is k_tiltMotorRight; a
        # higher output tilts that side further forward:
        LEFT_TILT_SERVO = 13
        RIGHT_TILT_SERVO = 12
        self.customise_SITL_commandline(
            [],
            model="quadplane-tilttrivec",
            wipe=True,
        )

        self.set_parameters({
            # FWD_THR gives the pilot direct control of the tilt angle in QACRO:
            "RC6_OPTION": 209,
            "Q_FWD_MANTHR_MAX": 100,
            # AIRMODE keeps the rate controllers running with the throttle closed,
            # so the vehicle can be held on the ground while it demands roll:
            "RC7_OPTION": 84,
            # vectoring uses sin(tilt) for roll and cos(tilt) for yaw, so a large
            # tilt angle makes the roll term the dominant one:
            "Q_TILT_MAX": 80,
        })
        self.context_set_message_rate_hz('SERVO_OUTPUT_RAW', 20)

        def tilt_offset():
            '''left tilt servo output minus right tilt servo output, in PWM'''
            m = self.assert_receive_message('SERVO_OUTPUT_RAW', timeout=5)
            left = getattr(m, "servo%u_raw" % LEFT_TILT_SERVO)
            right = getattr(m, "servo%u_raw" % RIGHT_TILT_SERVO)
            return left - right

        def wait_tilt_offset(minimum, timeout=10):
            '''wait for the tilt servos to split by minimum PWM, return signed offset'''
            tstart = self.get_sim_time()
            while True:
                offset = tilt_offset()
                if abs(offset) >= minimum:
                    self.progress("tilt offset %d" % offset)
                    return offset
                if self.get_sim_time_cached() - tstart > timeout:
                    raise NotAchievedException(
                        "tilt servos did not vector (offset=%d)" % offset)

        def wait_tilt_centred(maximum=15, timeout=10):
            '''wait for the tilt servos to come back together'''
            tstart = self.get_sim_time()
            while True:
                offset = tilt_offset()
                if abs(offset) <= maximum:
                    return
                if self.get_sim_time_cached() - tstart > timeout:
                    raise NotAchievedException(
                        "tilt servos did not centre (offset=%d)" % offset)

        def check_tilt_offset(name, want_positive, minimum=25, duration=2):
            '''check the tilt servos stay split the expected way for duration'''
            wait_tilt_offset(minimum)
            sign = 1 if want_positive else -1
            offsets = []
            tstart = self.get_sim_time()
            while self.get_sim_time_cached() - tstart < duration:
                offsets.append(tilt_offset() * sign)
            self.progress("%s: tilt offsets %d..%d (want >= %d)" %
                          (name, min(offsets), max(offsets), minimum))
            if min(offsets) < minimum:
                raise NotAchievedException(
                    "%s: tilt vectored the wrong way (offset=%d)" %
                    (name, min(offsets) * sign))

        self.change_mode('QACRO')
        self.wait_ready_to_arm()
        self.zero_throttle()
        self.set_rc(6, 1000)  # rotors up
        self.arm_vehicle()
        self.set_rc(7, 2000)  # air mode on

        self.start_subtest("roll vectors the tilt servos with the rotors tilted")
        self.set_rc(6, 2000)  # rotors forward to Q_TILT_MAX
        # both servos sit at the tilt angle while roll and yaw are neutral:
        self.wait_servo_channel_value(LEFT_TILT_SERVO, 1850, comparator=operator.gt, timeout=20)
        self.wait_servo_channel_value(RIGHT_TILT_SERVO, 1850, comparator=operator.gt, timeout=20)
        wait_tilt_centred()

        # a right roll demand must tilt the left rotor back, so that the
        # left side lifts and the right side drops:
        self.set_rc(1, 2000)
        check_tilt_offset("right roll", want_positive=False)

        self.set_rc(1, 1500)
        wait_tilt_centred()

        self.set_rc(1, 1000)
        check_tilt_offset("left roll", want_positive=True)

        self.set_rc(1, 1500)
        wait_tilt_centred()

        self.start_subtest("rudder vectors the tilt servos with the rotors up")
        # with the rotors up sin(tilt) is zero, so no roll vectoring is
        # applied and this checks the yaw half of the same calculation
        self.set_rc(6, 1000)
        self.wait_servo_channel_value(LEFT_TILT_SERVO, 1150, comparator=operator.lt, timeout=20)
        self.wait_servo_channel_value(RIGHT_TILT_SERVO, 1150, comparator=operator.lt, timeout=20)

        # right rudder tilts the left rotor forward, which yaws the nose right
        self.set_rc(4, 2000)
        check_tilt_offset("right rudder", want_positive=True)

        self.set_rc(4, 1500)
        self.set_rc(7, 1000)  # air mode off
        # air mode has been running the motors up, so the vehicle still
        # believes it is flying:
        self.disarm_vehicle(force=True)

    def KalaupapaCanyonRun(self):
        '''fly a scenic mission through the canyons around KalaupapaCliffs'''
        # The mission takes off from the clifftop and:
        #  - loiters up over the sea for a view of the cliffs (wp 2)
        #  - loiters down off the mouth of the valley south-east of home (wp 3)
        #  - runs south up the narrow, winding gorge at ~200-300m AMSL
        #    between walls rising to 500-1000m (wp 5-12)
        #  - carries on inland to the head of the canyon (wp 13-15)
        #  - spirals up out of it to clear the ridge east (wp 16)
        #  - crosses that ~950m ridge and carries on east over ground
        #    falling away below it (wp 18-20)
        #  - turns north where the eastern valley opens out that way
        #    (wp 21-24)
        #  - runs north down that valley out to the sea (wp 25-28)
        #  - flies back along the coast and VTOL-lands at home (wp 29-31)
        self.install_terrain_handlers_context()
        self.customise_SITL_commandline(["--home", "KalaupapaCliffs"])

        num_wp = self.load_mission("mission.txt")

        # monitor clearance above the SRTM terrain for the fixed-wing
        # part of the mission, from the end of the first loiter-up to
        # the final approach.  SITL's ground is placed relative to
        # home's altitude, which is ~19m below the SRTM height at home,
        # so this measure understates the true clearance
        current_seq = [0]
        min_clearance = {}  # seq -> (clearance, lat, lng, terrain_alt)

        def record_clearance(mav, m):
            t = m.get_type()
            if t == 'MISSION_CURRENT':
                current_seq[0] = m.seq
                return
            if t != 'GLOBAL_POSITION_INT':
                return
            seq = current_seq[0]
            if seq < 3 or seq > 29:
                return
            lat = m.lat * 1.0e-7
            lng = m.lon * 1.0e-7
            terrain_alt = self.elevationmodel.GetElevation(lat, lng)
            if terrain_alt is None:
                return
            clearance = m.alt * 0.001 - terrain_alt
            if seq not in min_clearance or clearance < min_clearance[seq][0]:
                min_clearance[seq] = (clearance, lat, lng, terrain_alt)

        self.install_message_hook_context(record_clearance)

        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.start_subtest("Loiter up over the sea")
        self.wait_current_waypoint(2, timeout=120)
        self.wait_altitude(590, 610, relative=False, timeout=300)

        self.start_subtest("Loiter down off the valley mouth")
        self.wait_current_waypoint(3, timeout=120)
        self.wait_altitude(170, 190, relative=False, timeout=300)

        self.start_subtest("Canyon run")
        self.wait_waypoint(5, 12, max_dist_to_final_wp_m=150, timeout=600)

        self.start_subtest("Inland run to the head of the canyon")
        self.wait_waypoint(13, 15, max_dist_to_final_wp_m=150, timeout=600)

        self.start_subtest("Spiral up out of the head of the canyon")
        self.wait_current_waypoint(16, timeout=300)
        self.wait_altitude(1110, 1130, relative=False, timeout=600)

        self.start_subtest("Ridge crossing")
        self.wait_current_waypoint(18, timeout=300)

        self.start_subtest("East until the valley turns north")
        self.wait_waypoint(19, 21, max_dist_to_final_wp_m=150, timeout=600)
        # the ground falls away east, and the mission comes down with it
        # rather than circling down as it used to
        self.wait_altitude(400, 650, relative=False, timeout=300)

        self.start_subtest("Valley run out to sea and home")
        self.wait_waypoint(22, num_wp-1, max_dist_to_final_wp_m=150, timeout=900)
        self.wait_disarmed(timeout=300)

        for seq in sorted(min_clearance.keys()):
            self.progress("wp %u: minimum terrain clearance %.1fm at (%f %f) terrain=%.0fm" %
                          ((seq,) + min_clearance[seq]))
        if len(min_clearance) == 0:
            raise NotAchievedException("Did not monitor terrain clearance")
        (worst_seq, worst) = min(min_clearance.items(), key=lambda x: x[1][0])
        if worst[0] < 40:
            raise NotAchievedException(
                "Came within %.1fm of terrain on the way to wp %u" %
                (worst[0], worst_seq))

    def VTOLMissionItemTypes(self):
        '''fly each way a QuadPlane lands a mission, and each way it returns
        to launch'''
        # each flight is a log of its own, which MAVProxy's tests of the
        # path it draws for a mission are recorded from.  A log starts as
        # the vehicle arms, with the mission and parameters it is flown
        # with, and a new one only once logging has stopped after landing.
        # Set before the restart below, so no log is open before the first
        self.set_parameters({
            "LOG_DISARMED": 0,
            "LOG_FILE_DSRMROT": 1,
        })
        # the missions are at CMAC, where the Plane tests fly
        self.customise_SITL_commandline(
            ["--home", "-35.362938,149.165085,585,354"])
        q_options = int(self.get_parameter("Q_OPTIONS"))
        fw_approach = 1 << 4  # QuadPlane::Option::MISSION_LAND_FW_APPROACH
        # every flight lands back at home, where the next takes off
        home = self.home_position_as_location()
        rtl_altitude = self.get_parameter("RTL_ALTITUDE")
        flights = [
            ("VTOL_LAND on an approach, asked for by param1",
             "vtol-land-approach.txt",
             {"Q_FW_LND_APR_RAD": 150, "Q_OPTIONS": q_options},
             True),
            ("VTOL_LAND straight in",
             "vtol-land.txt",
             {"Q_FW_LND_APR_RAD": 0, "Q_OPTIONS": q_options},
             False),
            ("VTOL_LAND on an approach, asked for by Q_OPTIONS",
             "vtol-land.txt",
             {"Q_FW_LND_APR_RAD": -120, "Q_OPTIONS": q_options | fw_approach},
             True),
        ]
        # QRTL comes down from the mission's 100m to RTL_ALTITUDE, and from
        # that to Q_RTL_ALT near home: far enough apart for both to show
        for (mode, name, rtl_alt) in ((1, "switching to QRTL", rtl_altitude),
                                      (2, "landing on an approach", rtl_altitude),
                                      (3, "as QRTL", 60)):
            flights.append((
                "RETURN_TO_LAUNCH %s: Q_RTL_MODE %u" % (name, mode),
                "rtl.txt",
                {"Q_FW_LND_APR_RAD": 0, "Q_OPTIONS": q_options,
                 "Q_RTL_MODE": mode, "RTL_ALTITUDE": rtl_alt},
                mode == 2))

        for (name, filename, params, approach) in flights:
            self.start_subtest(name)
            self.change_mode('QLOITER')
            self.set_parameters(params)
            self.load_mission(filename, strict=False)
            self.set_current_waypoint(1, check_afterwards=False)
            self.wait_ready_to_arm()
            self.context_push()
            self.context_collect('STATUSTEXT')
            # armed first, so the mission starts in the flight's log.
            # Opening that log is given a second of simulated time, which a
            # sped-up simulation can run out of; try again if so
            for attempt in range(3):
                try:
                    self.arm_vehicle()
                    break
                except ValueError:
                    if (attempt == 2 or self.statustext_in_collections(
                            "Logging not started") is None):
                        raise
                    self.context_clear_collection('STATUSTEXT')
            self.change_mode('AUTO')
            self.wait_disarmed(timeout=900)
            # the log goes on for a while after landing: until it stops,
            # anything set up for the next flight would land in it
            self.delay_sim_time(20, reason="for the log to stop")
            selected = self.statustext_in_collections(
                "Selected an approach path")
            self.context_pop()
            if approach and selected is None:
                raise NotAchievedException("Landed with no approach")
            if not approach and selected is not None:
                raise NotAchievedException("Landed on an approach")
            distance = self.get_distance(home, self.get_location())
            if distance > 15:
                raise NotAchievedException(
                    "Landed %.1fm from home" % distance)

    def ReturnEnergyMonitor(self):
        '''test the return energy monitor'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1500, 0, 100),
            # stay out of RTL, which keeps the destination it chose
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 1500, 0, 100),
        ])

        self.start_subtest("Takeoff sets the landing reserve and usable energy")
        self.wait_statustext("REM learned: land", check_context=True, timeout=120)
        self.wait_statustext("usable calc'd", check_context=True, timeout=10)

        self.start_subtest("Cruise power is learned in level flight")
        self.wait_current_waypoint(2, timeout=180)
        self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)

        self.start_subtest("A return without an approach is flown in hover")
        q_options = int(self.get_parameter("Q_OPTIONS"))
        no_approach_start_us = self.get_sim_time() * 1e6
        self.set_parameter("Q_OPTIONS", q_options | (1 << 16))  # DisableApproach
        self.delay_sim_time(10, reason="estimate a hover return")
        no_approach_end_us = self.get_sim_time() * 1e6
        self.set_parameter("Q_OPTIONS", q_options)

        self.start_subtest("The end of a return within Q_APPROACH_DIST is flown in hover")
        approach_dist = 300
        approach_start_us = self.get_sim_time() * 1e6
        self.set_parameter("Q_APPROACH_DIST", approach_dist)
        self.delay_sim_time(10, reason="estimate a return ending in hover")
        approach_end_us = self.get_sim_time() * 1e6
        self.set_parameter("Q_APPROACH_DIST", 0)

        # the hover return may warn, which must not satisfy the next subtest
        self.delay_sim_time(2, reason="estimate a fixed-wing return")
        self.context_clear_collection('STATUSTEXT')

        self.start_subtest("Too little usable energy is critical")
        self.set_parameter("REM_USE_WH", 1)
        self.wait_statustext("REM CRIT:", check_context=True, timeout=10)
        self.set_parameter("REM_USE_WH", 0)

        self.start_subtest("A rally point is the return destination")
        self.set_parameter("RALLY_INCL_HOME", 0)
        home = self.home_position_as_location()
        # far enough that QRTL makes a fixed-wing approach to it
        rally_loc = self.offset_location_ne(home, 400, 0)
        rally_loc.set_alt_m(100, AltFrame.ABOVE_HOME)
        rally_start_us = self.get_sim_time() * 1e6
        self.upload_rally_points_from_locations([rally_loc])
        rally_time_us = self.get_sim_time() * 1e6
        self.delay_sim_time(10, reason="estimate the return to the rally point")

        self.start_subtest("Disarm reports the landing energy used")
        self.change_mode('QRTL')
        self.wait_disarmed(timeout=300)
        self.wait_statustext("REM stats: land", check_context=True, timeout=10)
        m = self.wait_statustext("REM stats: landing used", check_context=True, timeout=10)
        used_wh = float(m.text.split("used ")[1].rstrip("Wh"))
        if used_wh <= 0:
            raise NotAchievedException("Landing used %.1fWh" % used_wh)

        self.assert_current_onboard_log_contains_message("REM")

        # the travel model must follow Q_OPTIONS DisableApproach
        dfreader = self.dfreader_for_current_onboard_log()
        models = {1: 0, 2: 0}
        while True:
            m = dfreader.recv_match(type='REM')
            if m is None or m.TimeUS > no_approach_end_us:
                break
            if m.TimeUS < no_approach_start_us - 10e6:
                continue
            want = 2 if m.TimeUS > no_approach_start_us + 2e6 else 1
            if m.TimeUS > no_approach_start_us and m.TimeUS <= no_approach_start_us + 2e6:
                continue
            if m.Model != want:
                raise NotAchievedException("REM.Model %u at %.1fs, want %u" % (m.Model, m.TimeUS * 1e-6, want))
            models[want] += 1
        if models[1] == 0 or models[2] == 0:
            raise NotAchievedException("REM.Model records: %s" % str(models))

        # the hover end of a return within Q_APPROACH_DIST must raise
        # the fixed-wing return energy per metre
        dfreader = self.dfreader_for_current_onboard_log()
        ret_wh_per_m = {False: [], True: []}
        while True:
            m = dfreader.recv_match(type='REM')
            if m is None or m.TimeUS > approach_end_us:
                break
            if m.Model != 1 or m.Dist < approach_dist + 100:
                continue
            if m.TimeUS > no_approach_start_us - 10e6 and m.TimeUS < no_approach_start_us:
                ret_wh_per_m[False].append(m.RetWh / m.Dist)
            elif m.TimeUS > approach_start_us + 2e6:
                ret_wh_per_m[True].append(m.RetWh / m.Dist)
        if len(ret_wh_per_m[False]) == 0 or len(ret_wh_per_m[True]) == 0:
            raise NotAchievedException("REM records: %s" % str(ret_wh_per_m))
        self.progress("REM.RetWh per km: %.2f to %.2f without Q_APPROACH_DIST, %.2f to %.2f with it" %
                      (1000 * min(ret_wh_per_m[False]), 1000 * max(ret_wh_per_m[False]),
                       1000 * min(ret_wh_per_m[True]), 1000 * max(ret_wh_per_m[True])))
        if min(ret_wh_per_m[True]) < 2 * max(ret_wh_per_m[False]):
            raise NotAchievedException("Q_APPROACH_DIST did not raise the return energy: %s" % str(ret_wh_per_m))

        # REM.Dist must follow the rally point rather than home
        dfreader = self.dfreader_for_current_onboard_log()
        pos = None
        checked = 0
        while checked < 5:
            m = dfreader.recv_match(type=['POS', 'REM'])
            if m is None:
                break
            if m.get_type() == 'POS':
                pos = m
                continue
            if pos is None or m.TimeUS < rally_time_us + 2e6:
                continue
            here = Location.latlon_only(pos.Lat, pos.Lng)
            to_rally = self.get_distance(here, rally_loc)
            to_home = self.get_distance(here, home)
            if abs(m.Dist - to_rally) > 20 or abs(m.Dist - to_home) < 100:
                raise NotAchievedException("REM.Dist %.0fm, rally %.0fm, home %.0fm" % (m.Dist, to_rally, to_home))
            checked += 1
        if checked == 0:
            raise NotAchievedException("No REM records after uploading the rally point")

        # the landing reserve must start from the rally point's height
        # rather than Q_RTL_ALT
        dfreader = self.dfreader_for_current_onboard_log()
        land_wh = {False: [], True: []}
        while True:
            m = dfreader.recv_match(type='REM')
            if m is None or m.TimeUS > rally_time_us + 10e6:
                break
            if m.Model != 1:
                continue
            if m.TimeUS > no_approach_end_us + 2e6 and m.TimeUS < rally_start_us:
                land_wh[False].append(m.LandWh)
            elif m.TimeUS > rally_time_us + 2e6:
                land_wh[True].append(m.LandWh)
        if len(land_wh[False]) == 0 or len(land_wh[True]) == 0:
            raise NotAchievedException("REM.LandWh records: %s" % str(land_wh))
        if min(land_wh[True]) < 1.5 * max(land_wh[False]):
            raise NotAchievedException("REM.LandWh %s at Q_RTL_ALT, %s to the rally point" %
                                       (str(land_wh[False]), str(land_wh[True])))

    def ReturnEnergyMonitorRecovery(self):
        '''test the return energy monitor recovers from configuration changes in flight'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "REM_BAT_IDX": 1,  # SITL has a single battery monitor
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            # keep flying in fixed-wing flight for the cruise changes
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 1500, 0, 100),
        ])

        self.start_subtest("Correcting an invalid battery index in flight recovers")
        self.wait_statustext("REM battery instance invalid", check_context=True, timeout=120)
        self.set_parameter("REM_BAT_IDX", 0)
        self.wait_current_waypoint(2, timeout=180)
        self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)
        if self.statustext_in_collections("REM learned: land"):
            raise NotAchievedException("Takeoff learned without a battery at arming")

        self.start_subtest("Enabling in flight starts a new flight")
        self.set_parameter("REM_ENABLE", 0)
        self.delay_sim_time(5, reason="let the monitor see it disabled")
        self.context_clear_collection('STATUSTEXT')
        self.set_parameter("REM_ENABLE", 1)
        self.wait_statustext("REM return energy monitoring active", check_context=True, timeout=10)
        m = self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)
        if self.statustext_in_collections("REM learned: land"):
            raise NotAchievedException("Takeoff learned after enabling in flight")

        self.start_subtest("Raising AIRSPEED_CRUISE relearns cruise power")
        cruise_w = float(m.text.split(" ")[-1].rstrip("W"))
        self.context_clear_collection('STATUSTEXT')
        self.set_parameter("AIRSPEED_CRUISE", self.get_parameter("AIRSPEED_CRUISE") + 4)
        m = self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)
        relearned_w = float(m.text.split(" ")[-1].rstrip("W"))
        if relearned_w < 1.1 * cruise_w:
            raise NotAchievedException("Cruise %.0fW relearned as %.0fW at a higher airspeed" % (cruise_w, relearned_w))

        self.change_mode('QRTL')
        self.wait_disarmed(timeout=300)

        self.start_subtest("A low hover without an estimate says so")
        self.context_clear_collection('STATUSTEXT')
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(3, 1650)
        self.wait_altitude(2, 4, relative=True, timeout=30)
        self.set_rc(3, 1500)
        self.wait_statustext("REM hover power unknown", check_context=True, timeout=90)
        self.wait_altitude(0, 5, relative=True, timeout=1)
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=60)

        self.start_subtest("A low hover without usable energy says so")
        self.context_clear_collection('STATUSTEXT')
        capacity = self.get_parameter("BATT_CAPACITY")
        self.set_parameter("BATT_CAPACITY", 0)
        self.change_mode('QLOITER')
        self.set_rc(3, 1000)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(3, 1650)
        self.wait_altitude(2, 4, relative=True, timeout=30)
        self.set_rc(3, 1500)
        self.wait_statustext("REM set USE_WH or battery capacity", check_context=True, timeout=90)
        self.wait_altitude(0, 5, relative=True, timeout=1)
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=60)
        self.set_parameter("BATT_CAPACITY", capacity)

        self.start_subtest("A VTOL climb of over a minute is a normal takeoff")
        self.context_clear_collection('STATUSTEXT')
        self.set_parameter("Q_PILOT_SPD_UP", 1)
        self.change_mode('QLOITER')
        self.set_rc(3, 1000)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        climb_start_s = self.get_sim_time()
        self.set_rc(3, 2000)
        self.wait_altitude(75, 85, relative=True, timeout=150)
        self.set_rc(3, 1500)
        if self.get_sim_time() - climb_start_s < 65:
            raise NotAchievedException("Climb was not over a minute")
        self.wait_statustext("REM learned: land", check_context=True, timeout=30)
        if self.statustext_in_collections("REM hover power unknown"):
            raise NotAchievedException("Hover power unknown during a normal takeoff")
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=180)

    def ReturnEnergyMonitorNoAirspeedControl(self):
        '''test the return energy monitor learns cruise without airspeed control'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
            # TECS flies on TRIM_THROTTLE, faster than AIRSPEED_CRUISE
            "ARSPD_USE": 0,
            "AIRSPEED_MIN": 8,
            "AIRSPEED_CRUISE": 9,
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            # far enough to relearn in level flight before the mission ends
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 6000, 0, 100),
        ])

        self.start_subtest("Cruise power and airspeed are learned at cruise throttle")
        self.wait_current_waypoint(2, timeout=180)
        m = self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)
        learned_airspeed = float(m.text.split(" ")[-1].rstrip("m/s"))
        if learned_airspeed < 9 * 1.2:
            raise NotAchievedException("Learned airspeed %.1fm/s is not above AIRSPEED_CRUISE" % learned_airspeed)
        learned_us = self.get_sim_time() * 1e6

        self.start_subtest("MIN_GROUNDSPEED does not raise the return power")
        self.delay_sim_time(10, reason="estimate the return")
        min_gs_us = self.get_sim_time() * 1e6
        self.set_parameter("MIN_GROUNDSPEED", 30)
        self.delay_sim_time(10, reason="estimate the return with MIN_GROUNDSPEED")
        min_gs_end_us = self.get_sim_time() * 1e6
        self.set_parameter("MIN_GROUNDSPEED", 0)
        if self.statustext_in_collections("REM return estimate"):
            raise NotAchievedException("No return estimate without airspeed control")

        self.start_subtest("Raising TRIM_THROTTLE relearns cruise power and airspeed")
        self.context_clear_collection('STATUSTEXT')
        self.set_parameter("TRIM_THROTTLE", self.get_parameter("TRIM_THROTTLE") + 15)
        m = self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)
        relearned_airspeed = float(m.text.split(" ")[-1].rstrip("m/s"))
        if relearned_airspeed < learned_airspeed + 1:
            raise NotAchievedException("Airspeed %.1fm/s relearned as %.1fm/s at a higher throttle" %
                                       (learned_airspeed, relearned_airspeed))

        self.change_mode('QRTL')
        self.wait_disarmed(timeout=400)

        # the return must be estimated at the learned airspeed
        dfreader = self.dfreader_for_current_onboard_log()
        ret_wh_per_m = {False: [], True: []}
        while True:
            m = dfreader.recv_match(type='REM')
            if m is None or m.TimeUS > min_gs_end_us:
                break
            if m.TimeUS < learned_us or m.Model != 1:
                continue
            if m.TimeUS > min_gs_us and m.TimeUS <= min_gs_us + 2e6:
                continue
            # the learned airspeed keeps following samples after it is announced
            if abs(m.AS - learned_airspeed) > 0.5:
                raise NotAchievedException("REM.AS %.1f, learned %.1f" % (m.AS, learned_airspeed))
            if m.Dist > 100:
                ret_wh_per_m[m.TimeUS > min_gs_us + 2e6].append(m.RetWh / m.Dist)
        if len(ret_wh_per_m[False]) == 0 or len(ret_wh_per_m[True]) == 0:
            raise NotAchievedException("REM records: %s" % str(ret_wh_per_m))
        if max(ret_wh_per_m[True]) > 1.1 * max(ret_wh_per_m[False]):
            raise NotAchievedException("MIN_GROUNDSPEED raised the return energy: %s" % str(ret_wh_per_m))

    def ReturnEnergyMonitorNoAirspeedControlBattComp(self):
        '''test the return energy monitor learns cruise with battery compensation'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
            "ARSPD_USE": 0,
            "AIRSPEED_MIN": 8,
            "AIRSPEED_CRUISE": 9,
            # scales the throttle output by about 1.5
            "FWD_BAT_VOLT_MAX": 18.9,
            "FWD_BAT_VOLT_MIN": 10,
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1500, 0, 100),
        ])
        self.wait_current_waypoint(2, timeout=180)
        self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)

        self.change_mode('QRTL')
        self.wait_disarmed(timeout=400)

        self.start_subtest("FBWA at the raw trim throttle")
        # FBWA has no battery compensation but the return does, so power
        # at the raw trim throttle is below the return power.  The
        # transition is made in FBWA, which does not run TECS, so its
        # synthetic airspeed must not be taken for airspeed control
        trim = self.get_parameter("TRIM_THROTTLE")
        # a changed capacity recharges the simulated battery
        self.set_parameters({
            "SIM_BATT_CAP_AH": 2 * self.get_parameter("SIM_BATT_CAP_AH"),
            "BATT_CAPACITY": 2 * self.get_parameter("BATT_CAPACITY"),
        })
        self.reboot_sitl()
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.takeoff(150, 'QLOITER', timeout=180)
        self.context_clear_collection('STATUSTEXT')
        self.change_mode('FBWA')
        self.set_rc(3, 2000)
        self.wait_statustext("Transition done", check_context=True, timeout=120)
        # fly straight out, as close to home the return is in hover
        self.set_rc(3, int(1000 + 10 * trim))
        self.delay_sim_time(60, reason="fly at the raw trim throttle")
        if self.statustext_in_collections("REM learned: cruise"):
            raise NotAchievedException("Learned cruise below the return throttle")

        # the battery is at about 12.6V, so the compensated trim is
        # about 1.5 times the raw trim
        self.set_rc(3, int(1000 + 15 * trim))
        self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)
        self.set_rc(3, 1500)
        self.change_mode('QRTL')
        self.wait_disarmed(timeout=600)
        self.zero_throttle()

    def ReturnEnergyMonitorNoAirspeedControlWind(self):
        '''test the return energy monitor forgets airspeed learned before the wind estimate'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
            "ARSPD_USE": 0,
            "AIRSPEED_MIN": 8,
            "AIRSPEED_CRUISE": 9,
            # a tailwind on the first leg, before the wind is estimated
            "SIM_WIND_SPD": 8,
            "SIM_WIND_DIR": 180,
        })
        self.reboot_sitl()

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1500, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1500, 1000, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 1000, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, 100),
        ])
        self.wait_current_waypoint(4, timeout=600)
        self.delay_sim_time(60, reason="forget the downwind first leg")
        end_us = self.get_sim_time() * 1e6
        self.change_mode('QRTL')
        self.wait_disarmed(timeout=400)

        # the wind is estimated soon after the first turn, so the learned
        # airspeed must then follow the true airspeed, not the
        # groundspeed of the downwind first leg
        dfreader = self.dfreader_for_current_onboard_log()
        true_airspeed = []
        rem_airspeed = None
        while True:
            m = dfreader.recv_match(type=['ARSP', 'REM'])
            if m is None or m.TimeUS > end_us:
                break
            if m.TimeUS < end_us - 30e6:
                continue
            if m.get_type() == 'ARSP':
                true_airspeed.append(m.Airspeed)
            elif m.Model == 1:
                rem_airspeed = m.AS
        if rem_airspeed is None or len(true_airspeed) == 0:
            raise NotAchievedException("No REM or ARSP records on the third leg")
        true_airspeed = sum(true_airspeed) / len(true_airspeed)
        self.progress("REM.AS %.1fm/s, true airspeed %.1fm/s" % (rem_airspeed, true_airspeed))
        if abs(rem_airspeed - true_airspeed) > 0.04 * true_airspeed:
            raise NotAchievedException("REM.AS %.1fm/s, true airspeed %.1fm/s" % (rem_airspeed, true_airspeed))

    def ReturnEnergyMonitorZeroRadius(self):
        '''test the return energy monitor at home with a zero QRTL return radius'''
        self.set_parameters({
            "REM_ENABLE": 0,
            "BATT_MONITOR": 4,
            "WP_LOITER_RAD": 0,
            "RTL_RADIUS": 0,
        })
        self.reboot_sitl()
        self.change_mode('QLOITER')

        for enable in 0, 1:
            self.start_subtest("A disarmed Q mode at home with REM_ENABLE %u" % enable)
            self.set_parameter("REM_ENABLE", enable)
            self.delay_sim_time(10, reason="let the monitor run")
            self.wait_heartbeat()
            if self.get_parameter("REM_ENABLE") != enable:
                raise NotAchievedException("REM_ENABLE not %u" % enable)

    def ReturnEnergyMonitorVoltageOnly(self):
        '''test the return energy monitor reports a battery monitor without energy in fixed-wing flight'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 3,  # voltage only
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1500, 0, 100),
        ])
        self.wait_current_waypoint(2, timeout=180)
        self.wait_statustext("Transition done", check_context=True, timeout=60)
        # only a message in fixed-wing flight counts
        self.context_clear_collection('STATUSTEXT')
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)

        self.change_mode('QRTL')
        self.wait_disarmed(timeout=300)

    def ReturnEnergyMonitorVoltageLost(self):
        '''test the return energy monitor reports a battery voltage that drops to zero'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()

        # the voltage pin moved to an unused one, which reads 0V in SITL:
        # the monitor stays healthy and counts mAh, but no longer Wh.
        # Disarmed, as for a pack unplugged on the bench, it is not a loss
        volt_pin = self.get_parameter("BATT_VOLT_PIN")
        self.wait_ready_to_arm()
        self.set_parameter("BATT_VOLT_PIN", 5)
        self.delay_sim_time(3, reason="let the monitor see 0V disarmed")
        self.set_parameter("BATT_VOLT_PIN", volt_pin)

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 1500, 0, 100),
        ])
        self.wait_statustext("REM learned: cruise", check_context=True, timeout=240)
        if self.statustext_in_collections("REM consumed energy unavailable"):
            raise NotAchievedException("0V while disarmed taken for lost energy")

        self.context_clear_collection('STATUSTEXT')
        self.set_parameter("BATT_VOLT_PIN", 5)
        # errors are held back for 30s after the last REM message
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)

        # the Wh missed while the voltage read 0V are not recovered, so the
        # flight stays without an estimate when the voltage returns
        self.set_parameter("BATT_VOLT_PIN", volt_pin)
        restore_time_us = self.get_sim_time() * 1e6
        self.context_clear_collection('STATUSTEXT')
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)

        self.context_clear_collection('STATUSTEXT')
        self.change_mode('QRTL')
        self.wait_disarmed(timeout=300)
        self.wait_statustext("REM stats: consumed energy unavailable", check_context=True, timeout=10)

        dfreader = self.dfreader_for_current_onboard_log()
        while True:
            m = dfreader.recv_match(type='REM')
            if m is None:
                break
            if m.TimeUS > restore_time_us + 2e6:
                raise NotAchievedException("REM estimated %.0fs after the voltage returned" %
                                           ((m.TimeUS - restore_time_us) * 1e-6))

        self.start_subtest("The Wh missed stay missing on the next flight")
        self.context_clear_collection('STATUSTEXT')
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.takeoff(30, 'QLOITER')
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

    def ReturnEnergyMonitorLateVoltage(self):
        '''test the return energy monitor reports energy missed before the battery voltage first appeared'''
        # a monitor reading 0V from boot is taken for a current-only one
        # until its voltage appears.  Current counted before then gave no Wh
        self.set_parameters({
            "REM_ENABLE": 1,
            "REM_USE_WH": 50,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()
        volt_pin = self.get_parameter("BATT_VOLT_PIN")
        self.set_parameter("BATT_VOLT_PIN", 5)
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.takeoff(30, 'QLOITER')
        self.delay_sim_time(10, reason="draw current with no voltage")
        self.context_clear_collection('STATUSTEXT')
        self.set_parameter("BATT_VOLT_PIN", volt_pin)
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

        self.start_subtest("A voltage first appearing after the flight")
        self.zero_throttle()
        self.set_parameter("BATT_VOLT_PIN", 5)
        self.reboot_sitl()
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.takeoff(30, 'QLOITER')
        self.context_clear_collection('STATUSTEXT')
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)
        self.zero_throttle()
        # no Wh were counted, so the summary has no energy left either.
        # Restoring the voltage only after it also makes sure the
        # monitor saw the disarm at 0V
        self.wait_statustext("REM stats: consumed energy unavailable", check_context=True, timeout=10)
        self.set_parameter("BATT_VOLT_PIN", volt_pin)
        self.delay_sim_time(3, reason="let the monitor see the voltage disarmed")
        self.change_mode('QLOITER')
        self.context_clear_collection('STATUSTEXT')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.takeoff(30, 'QLOITER')
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

    def ReturnEnergyMonitorLossWhileDisabled(self):
        '''test the return energy monitor reports a voltage dropout in flight while it was disabled'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "REM_USE_WH": 50,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()
        volt_pin = self.get_parameter("BATT_VOLT_PIN")

        self.context_collect('STATUSTEXT')
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.takeoff(30, 'QLOITER')
        self.set_parameter("REM_ENABLE", 0)
        self.set_parameter("BATT_VOLT_PIN", 5)
        self.delay_sim_time(5, reason="draw current with no voltage")
        self.set_parameter("BATT_VOLT_PIN", volt_pin)
        self.delay_sim_time(3, reason="let the monitor see the voltage")
        self.context_clear_collection('STATUSTEXT')
        self.set_parameter("REM_ENABLE", 1)
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

    def ReturnEnergyMonitorUnhealthy(self):
        '''test the return energy monitor reports energy missed while the battery monitor was unhealthy'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 1500, 0, 100),
        ])
        self.wait_statustext("REM learned: cruise", check_context=True, timeout=240)

        # an unset current pin makes the analog monitor unhealthy.  Many
        # monitors count no energy while unhealthy, so once it recovers
        # the flight stays without an estimate
        curr_pin = self.get_parameter("BATT_CURR_PIN")
        self.context_clear_collection('STATUSTEXT')
        self.set_parameter("BATT_CURR_PIN", -1)
        self.wait_statustext("REM battery monitor unhealthy", check_context=True, timeout=60)
        self.set_parameter("BATT_CURR_PIN", curr_pin)
        restore_time_us = self.get_sim_time() * 1e6
        self.context_clear_collection('STATUSTEXT')
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)

        self.change_mode('QRTL')
        self.wait_disarmed(timeout=300)

        dfreader = self.dfreader_for_current_onboard_log()
        while True:
            m = dfreader.recv_match(type='REM')
            if m is None:
                break
            if m.TimeUS > restore_time_us + 2e6:
                raise NotAchievedException("REM estimated %.0fs after the monitor recovered" %
                                           ((m.TimeUS - restore_time_us) * 1e-6))

    def ReturnEnergyMonitorCurrentLost(self):
        '''test the return energy monitor reports energy missed while a healthy battery had no current'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "REM_USE_WH": 50,
            "BATT_MONITOR": 29,  # scripting
            "SCR_ENABLE": 1,
        })
        # the battery stays healthy without a current while SCR_USER1 is
        # set, and counts no energy
        self.install_script_content_context("rem-battery.lua", """
local no_current = Parameter("SCR_USER1")
function update()
    local state = BattMonitorScript_State()
    state:healthy(true)
    state:voltage(12.6)
    if no_current:get() == 0 then
        state:current_amps(20)
    end
    battery:handle_scripting(0, state)
    return update, 100
end
return update()
""")
        self.reboot_sitl()

        def lose_current():
            self.set_parameter("SCR_USER1", 1)
            self.delay_sim_time(3, reason="draw power with no current reading")
            self.set_parameter("SCR_USER1", 0)
            self.delay_sim_time(2, reason="let the monitor see the current")

        self.context_collect('STATUSTEXT')

        self.start_subtest("No current in a hover")
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.takeoff(30, 'QLOITER')
        self.wait_statustext("REM learned: land", check_context=True, timeout=60)
        if self.statustext_in_collections("REM consumed energy unavailable"):
            raise NotAchievedException("Energy lost with a current reading")
        lose_current()
        # the Wh missed are not recovered, so the flight stays without an
        # estimate when the current returns
        self.context_clear_collection('STATUSTEXT')
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)
        self.wait_statustext("REM stats: consumed energy unavailable", check_context=True, timeout=10)

        self.start_subtest("No current during the takeoff")
        self.zero_throttle()
        self.reboot_sitl()
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.context_clear_collection('STATUSTEXT')
        self.set_rc(3, 1700)
        self.wait_altitude(3, 15, relative=True, timeout=30)
        lose_current()
        if self.statustext_in_collections("REM learned: land"):
            raise NotAchievedException("Learned a takeoff before it finished")
        self.context_clear_collection('STATUSTEXT')
        self.set_rc(3, 1500)
        self.wait_statustext("REM consumed energy unavailable", check_context=True, timeout=60)
        if self.statustext_in_collections("REM learned: land"):
            raise NotAchievedException("Learned a takeoff with energy missing")
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

    def ReturnEnergyMonitorNoCruisePower(self):
        '''test the return energy monitor reports cruise power that cannot be learned'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "REM_USE_WH": 50,
            "BATT_MONITOR": 31,  # current only, so no battery power
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 1500, 0, 100),
        ])
        self.wait_statustext("Transition done", check_context=True, timeout=120)
        self.wait_statustext("REM cruise power not learned", check_context=True, timeout=180)
        if self.statustext_in_collections("REM learned: cruise"):
            raise NotAchievedException("Cruise power learned without battery power")

        self.change_mode('QRTL')
        self.wait_disarmed(timeout=300)

    def ReturnEnergyMonitorPauseTime(self):
        '''test the return energy monitor adds Q_RTL_PAUSE_TIME to the landing reserve'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(3, 1800)
        self.wait_altitude(18, 22, relative=True, timeout=30)
        self.set_rc(3, 1500)
        self.wait_statustext("REM learned: land", check_context=True, timeout=30)
        self.delay_sim_time(10, reason="estimate the landing reserve")
        pause_us = self.get_sim_time() * 1e6
        self.set_parameter("Q_RTL_PAUSE_TIME", 10)
        self.delay_sim_time(10, reason="estimate the landing reserve with a pause")
        pause_end_us = self.get_sim_time() * 1e6
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

        # the pause is hover time, so it must raise the reserve
        dfreader = self.dfreader_for_current_onboard_log()
        land_wh = {False: [], True: []}
        while True:
            m = dfreader.recv_match(type='REM')
            if m is None or m.TimeUS > pause_end_us:
                break
            if m.TimeUS > pause_us - 8e6 and m.TimeUS < pause_us:
                land_wh[False].append(m.LandWh)
            elif m.TimeUS > pause_us + 2e6:
                land_wh[True].append(m.LandWh)
        if len(land_wh[False]) == 0 or len(land_wh[True]) == 0:
            raise NotAchievedException("REM.LandWh records: %s" % str(land_wh))
        self.progress("REM.LandWh %.2f to %.2f without Q_RTL_PAUSE_TIME, %.2f to %.2f with it" %
                      (min(land_wh[False]), max(land_wh[False]), min(land_wh[True]), max(land_wh[True])))
        if min(land_wh[True]) < 1.1 * max(land_wh[False]):
            raise NotAchievedException("Q_RTL_PAUSE_TIME did not raise the landing reserve: %s" % str(land_wh))

    def ReturnEnergyMonitorForcedAssist(self):
        '''test the return energy monitor reports forward flight with VTOL assist forced on'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
            "Q_OPTIONS": 128,  # force VTOL assist on
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 1500, 0, 100),
        ])
        self.wait_current_waypoint(2, timeout=180)
        self.wait_statustext("REM no estimate in assisted flight", check_context=True, timeout=120)

        self.change_mode('QRTL')
        self.wait_disarmed(timeout=300)

    def ReturnEnergyMonitorGlide(self):
        '''test the return energy monitor does not learn cruise power in a descent'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
            "TECS_SINK_MAX": 1.4,  # a glide slow enough to pass the climb rate check
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1500, 0, 250),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 1500, 0, 100),
        ])
        self.wait_current_waypoint(3, timeout=240)
        self.wait_altitude(240, 260, relative=True, timeout=60)
        self.wait_climbrate(-1.5, -1.0, timeout=60)

        # a new cruise airspeed restarts learning, so the glide comes first
        self.context_clear_collection('STATUSTEXT')
        cruise_airspeed = self.get_parameter("AIRSPEED_CRUISE")
        self.set_parameter("AIRSPEED_CRUISE", cruise_airspeed * 0.95)
        self.delay_sim_time(60, reason="glide at cruise airspeed")
        self.wait_climbrate(-1.5, -1.0, timeout=1)
        if self.statustext_in_collections("REM learned: cruise"):
            raise NotAchievedException("Cruise power learned in a glide")

        self.wait_altitude(90, 110, relative=True, timeout=120)
        m = self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)
        cruise_w = float(m.text.split("cruise ")[1].split("W")[0])
        if cruise_w < 100:
            raise NotAchievedException("Cruise power %.0fW learned in a glide" % cruise_w)

        self.change_mode('QRTL')
        self.wait_disarmed(timeout=300)

    def ReturnEnergyMonitorUpdraft(self):
        '''test the return energy monitor does not learn cruise power on low throttle in rising air'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()

        self.context_collect('STATUSTEXT')
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 1500, 0, 100),
        ])
        self.wait_current_waypoint(2, timeout=180)
        self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)

        self.set_parameters({
            "SIM_WIND_DIR_Z": 90,  # pure updraft
            "SIM_WIND_SPD": 7,
        })
        self.delay_sim_time(20, reason="settle in the updraft")

        # a new cruise airspeed restarts learning, so the updraft comes first
        self.context_clear_collection('STATUSTEXT')
        cruise_airspeed = self.get_parameter("AIRSPEED_CRUISE")
        self.set_parameter("AIRSPEED_CRUISE", cruise_airspeed * 0.95)
        self.delay_sim_time(60, reason="fly level in the updraft")
        if self.statustext_in_collections("REM learned: cruise"):
            raise NotAchievedException("Cruise power learned on low throttle in an updraft")

        self.set_parameter("SIM_WIND_SPD", 0)
        self.wait_statustext("REM learned: cruise", check_context=True, timeout=120)

        self.change_mode('QRTL')
        self.wait_disarmed(timeout=300)

    def ReturnEnergyMonitorQuickRearm(self):
        '''test the return energy monitor sees a disarm and rearm between two of its updates'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.context_collect('STATUSTEXT')
        self.arm_vehicle()
        self.wait_statustext("REM return energy monitoring active", check_context=True, timeout=10)

        # a forced disarm and arm sent without waiting for the first
        # ACK usually fall within one 1Hz update.  Each must still be a
        # new arming
        for i in range(5):
            self.delay_sim_time(2, reason="let the monitor see the arming")
            self.context_clear_collection('STATUSTEXT')
            self.send_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=0, p2=21196)
            self.send_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=2989)
            self.wait_armed()
            self.wait_statustext("REM return energy monitoring active", check_context=True, timeout=5)
        self.disarm_vehicle(force=True)

    def ReturnEnergyMonitorQRTLDestination(self):
        '''test the return energy monitor prices the destination QRTL chose'''
        self.return_energy_monitor_destination('QRTL')

    def ReturnEnergyMonitorRTLDestination(self):
        '''test the return energy monitor prices the destination RTL chose'''
        # QRTL takes over at RTL_ALTITUDE and lands from there
        self.return_energy_monitor_destination('RTL', {"Q_RTL_MODE": 1, "RTL_ALTITUDE": 150}, rtl_landing=True)

    def ReturnEnergyMonitorRTLApproach(self):
        '''test the return energy monitor prices an RTL VTOL approach landing from Q_RTL_ALT'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
            "Q_RTL_MODE": 2,
            "RTL_ALTITUDE": 150,
        })
        self.reboot_sitl()

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 2000, 0, 100),
        ])
        self.wait_current_waypoint(2, timeout=180)
        self.wait_distance_to_home(1500, 2100, timeout=120)

        # a VTOL approach loiters down to Q_RTL_ALT in fixed-wing flight,
        # so neither RTL_ALTITUDE nor the height while loitering down near
        # home may raise the landing reserve
        return_time_us = self.get_sim_time() * 1e6
        self.change_mode('RTL')
        self.wait_disarmed(timeout=600)

        dfreader = self.dfreader_for_current_onboard_log()
        land_wh_before = None
        near_home = 0
        while True:
            m = dfreader.recv_match(type=['REM', 'MODE'])
            if m is None:
                break
            if m.get_type() == 'MODE':
                if m.TimeUS > return_time_us and m.Mode != 11:
                    # RTL hands over to QRTL for the VTOL landing
                    break
                continue
            if m.TimeUS < return_time_us:
                land_wh_before = m.LandWh
                continue
            if m.TimeUS < return_time_us + 10e6:
                continue
            if m.LandWh > 1.1 * land_wh_before:
                raise NotAchievedException("REM.LandWh %.1f in RTL, %.1f before it" % (m.LandWh, land_wh_before))
            if m.Dist < 300:
                near_home += 1
        if near_home == 0:
            raise NotAchievedException("No REM records near home in RTL")

    def return_energy_monitor_takeoff_land_wh(self, low_hover_s=0, slow_climb_ms=0, ground_wait_s=0, shift_hold_s=0,
                                              stats=False):
        '''take off in QLOITER and return the landing energy REM learned
        from it'''
        self.change_mode('QLOITER')
        self.set_rc(3, 1000)
        self.wait_ready_to_arm()
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.arm_vehicle()
        top_alt = 20
        if ground_wait_s > 0:
            # lift the motors briefly, then settle back on the ground
            # with the throttle released, where REM takes no samples
            self.change_mode('QSTABILIZE')
            self.set_rc(3, 1600)
            self.delay_sim_time(3, reason="blip the motors")
            self.set_rc(3, 1000)
            self.wait_altitude(-1, 0.3, relative=True, timeout=30)
            self.delay_sim_time(ground_wait_s, reason="wait on the ground")
            self.change_mode('QLOITER')
        if low_hover_s > 0:
            self.set_rc(3, 1700)
            self.wait_altitude(1.5, 3, relative=True, timeout=30)
            self.set_rc(3, 1500)
            self.wait_statustext("REM takeoff learning waiting for 5m", check_context=True, timeout=30)
            # a hover flight may never climb above 5m, so the loaded
            # voltage of the low hover sets the usable energy
            self.wait_statustext("usable calc'd", check_context=True, timeout=10)
            self.delay_sim_time(low_hover_s, reason="hover low down")
        if shift_hold_s > 0:
            # a small height change too slow to count as climbing, then
            # a hold at the new height
            alt = self.get_altitude(relative=True)
            spd_up = self.get_parameter("Q_PILOT_SPD_UP")
            self.set_parameter("Q_PILOT_SPD_UP", 0.2)
            self.set_rc(3, 2000)
            self.wait_altitude(alt + 0.35, alt + 0.6, relative=True, timeout=30)
            self.set_rc(3, 1500)
            self.set_parameter("Q_PILOT_SPD_UP", spd_up)
            self.delay_sim_time(shift_hold_s, reason="hold at the new height")
        if slow_climb_ms > 0:
            # below TAKEOFF_LEVEL_CLIMB_MS, to a takeoff just above 5m,
            # so leaving the climb out would leave almost nothing of
            # the takeoff.  After a low hover this is a gentle climb
            # away from it
            spd_up = self.get_parameter("Q_PILOT_SPD_UP")
            self.set_parameter("Q_PILOT_SPD_UP", slow_climb_ms)
            self.set_rc(3, 2000)
            self.wait_altitude(4.3, 4.8, relative=True, timeout=4.5 / slow_climb_ms + 30)
            self.set_parameter("Q_PILOT_SPD_UP", spd_up)
            top_alt = 7
        self.set_rc(3, 1800)
        self.wait_altitude(top_alt - 2, top_alt + 2, relative=True, timeout=60)
        self.set_rc(3, 1500)
        m = self.wait_statustext("REM learned: land", check_context=True, timeout=30)
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)
        learned_wh = float(m.text.split("land ")[1].split("Wh")[0])
        if stats:
            # the reserve REM held, reported at disarm
            m = self.wait_statustext(r"REM stats: land \d", regex=True, check_context=True, timeout=10)
            reserve_wh = float(m.text.split("land ")[1].split("Wh")[0])
            self.context_pop()
            return learned_wh, reserve_wh
        if ground_wait_s > 0:
            # the measurement starts again after the wait, as the samples
            # REM takes before and after it cannot tell how long it was
            started = [x for x in self.context_collection('STATUSTEXT')
                       if "REM takeoff learning started" in x.text]
            if len(started) != 2:
                raise NotAchievedException("Takeoff learning started %u times" % len(started))
        self.context_pop()
        return learned_wh

    def ReturnEnergyMonitorLandOverride(self):
        '''test REM_LAND_WH replaces the learned landing reserve'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()

        self.start_subtest("A value below the learned landing energy")
        self.set_parameter("REM_LAND_WH", 1)
        learned_wh, reserve_wh = self.return_energy_monitor_takeoff_land_wh(stats=True)
        self.progress("REM_LAND_WH 1: learned %.1fWh, reserve %.1fWh" % (learned_wh, reserve_wh))
        if learned_wh < 2 or abs(reserve_wh - 1) > 0.05:
            raise NotAchievedException("REM_LAND_WH not used: learned %.1fWh, reserve %.1fWh" %
                                       (learned_wh, reserve_wh))

        self.start_subtest("A value above the learned landing energy")
        self.set_parameter("REM_LAND_WH", 50)
        learned_wh, reserve_wh = self.return_energy_monitor_takeoff_land_wh(stats=True)
        self.progress("REM_LAND_WH 50: learned %.1fWh, reserve %.1fWh" % (learned_wh, reserve_wh))
        if learned_wh >= 50 or abs(reserve_wh - 50) > 0.05:
            raise NotAchievedException("REM_LAND_WH not used: learned %.1fWh, reserve %.1fWh" %
                                       (learned_wh, reserve_wh))

    def ReturnEnergyMonitorLowHover(self):
        '''test the return energy monitor leaves a hover low down out of the takeoff, but not a slow climb'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()

        self.start_subtest("A straight climb")
        straight_wh = self.return_energy_monitor_takeoff_land_wh()

        self.start_subtest("A hover at 2m before the climb is left out")
        low_hover_wh = self.return_energy_monitor_takeoff_land_wh(low_hover_s=40)

        self.start_subtest("A slow climb is kept")
        slow_climb_wh = self.return_energy_monitor_takeoff_land_wh(slow_climb_ms=0.2)

        self.start_subtest("A climb slow enough to stay in the pause band is kept")
        slower_climb_wh = self.return_energy_monitor_takeoff_land_wh(slow_climb_ms=0.08)

        self.start_subtest("A gentle climb away from a hover at 2m is kept")
        short_hover_climb_wh = self.return_energy_monitor_takeoff_land_wh(low_hover_s=5, slow_climb_ms=0.2)
        hover_climb_wh = self.return_energy_monitor_takeoff_land_wh(low_hover_s=40, slow_climb_ms=0.2)

        self.start_subtest("A hold after a small height change is left out")
        shift_hold_wh = self.return_energy_monitor_takeoff_land_wh(low_hover_s=5, shift_hold_s=60)

        self.start_subtest("A wait on the ground before the climb is left out")
        # a long landing time, so the takeoff's average power sets the
        # landing reserve rather than its scaled energy
        self.set_parameter("Q_RTL_PAUSE_TIME", 60)
        straight_pause_wh = self.return_energy_monitor_takeoff_land_wh()
        ground_wait_wh = self.return_energy_monitor_takeoff_land_wh(ground_wait_s=40)

        self.progress("REM learned land %.1fWh straight, %.1fWh after a low hover, %.1fWh and %.1fWh after slow "
                      "climbs, %.1fWh and %.1fWh after short and long low hovers and a slow climb, %.1fWh after a "
                      "hold at a shifted height; with Q_RTL_PAUSE_TIME %.1fWh straight, %.1fWh after a wait on the "
                      "ground" %
                      (straight_wh, low_hover_wh, slow_climb_wh, slower_climb_wh, short_hover_climb_wh,
                       hover_climb_wh, shift_hold_wh, straight_pause_wh, ground_wait_wh))
        for hover_wh in low_hover_wh, shift_hold_wh:
            if hover_wh > 1.1 * straight_wh:
                raise NotAchievedException("Low hover raised the landing energy: %.1fWh vs %.1fWh" %
                                           (hover_wh, straight_wh))
        # a slow climb uses more energy per metre than a fast one
        for climb_wh in slow_climb_wh, slower_climb_wh:
            if climb_wh < straight_wh:
                raise NotAchievedException("Slow climb lowered the landing energy: %.1fWh vs %.1fWh" %
                                           (climb_wh, straight_wh))
        if slower_climb_wh < slow_climb_wh:
            raise NotAchievedException("Slower climb learned less than a slow one: %.1fWh vs %.1fWh" %
                                       (slower_climb_wh, slow_climb_wh))
        # the pause is left out however gently the climb leaves it
        if hover_climb_wh > 1.1 * short_hover_climb_wh:
            raise NotAchievedException("Low hover before a slow climb raised the landing energy: %.1fWh vs %.1fWh" %
                                       (hover_climb_wh, short_hover_climb_wh))
        if ground_wait_wh < 0.8 * straight_pause_wh:
            raise NotAchievedException("Wait on the ground lowered the landing energy: %.1fWh vs %.1fWh" %
                                       (ground_wait_wh, straight_pause_wh))

    def ReturnEnergyMonitorEnableInHover(self):
        '''test the return energy monitor measures the usable energy when enabled in a hover'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
        })
        self.reboot_sitl()

        self.start_subtest("A hover at 2m")
        # a hover flight may never climb above 5m
        self.set_parameter("REM_ENABLE", 0)
        self.change_mode('QLOITER')
        self.set_rc(3, 1000)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(3, 1700)
        self.wait_altitude(1.5, 3, relative=True, timeout=30)
        self.set_rc(3, 1500)
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameter("REM_ENABLE", 1)
        self.wait_statustext("usable calc'd", check_context=True, timeout=30)
        self.context_pop()
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)

        self.start_subtest("A hover at 10m")
        self.set_parameter("REM_ENABLE", 0)
        self.set_rc(3, 1000)
        self.takeoff(10, 'QLOITER')

        # the takeoff cannot be measured, but the voltage under load
        # still sets the usable energy once the height is held
        self.context_collect('STATUSTEXT')
        self.set_parameter("REM_ENABLE", 1)
        self.wait_statustext("REM return energy monitoring active", check_context=True, timeout=10)
        self.wait_statustext("usable calc'd", check_context=True, timeout=30)

        self.change_mode('QLAND')
        self.wait_disarmed(timeout=120)
        if self.statustext_in_collections("REM learned: land"):
            raise NotAchievedException("Learned a takeoff that was not measured")

    def ReturnEnergyMonitorHighHover(self):
        '''test the return energy monitor prices a VTOL descent from a high hover inside the QRTL return radius'''
        # as in QRTLInsideRadiusStaysVTOL the VTOL return radius is 225m
        # and the transition threshold 117m.  QRTL from a hover between
        # the two goes straight to POSITION1 and descends in VTOL flight
        # from the current height, not from Q_RTL_ALT
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
            "RTL_RADIUS": 150,
            "Q_TRANS_DECEL": 4,
        })
        self.reboot_sitl()
        self.change_mode('QLOITER')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.context_collect('STATUSTEXT')
        self.takeoff(150, 'QLOITER', timeout=180)
        # REM starts estimating once the takeoff is measured
        self.wait_statustext("REM learned: land", check_context=True, timeout=60)
        self.delay_sim_time(5, reason="estimate the landing above home")

        self.set_rc(2, 1100)
        self.wait_distance_to_home(150, 190, timeout=120)
        self.set_rc(2, 1500)
        self.wait_groundspeed(0, 1, timeout=60)
        self.wait_distance_to_home(130, 210)
        out_us = self.get_sim_time() * 1e6
        self.delay_sim_time(5, reason="estimate the return")
        self.change_mode('QLAND')
        self.wait_disarmed(timeout=300)

        dfreader = self.dfreader_for_current_onboard_log()
        land_wh_home = None
        land_wh_out = None
        while True:
            m = dfreader.recv_match(type='REM')
            if m is None:
                break
            if land_wh_home is None:
                land_wh_home = m.LandWh
            elif m.TimeUS > out_us:
                land_wh_out = m.LandWh
                break
        if land_wh_home is None or land_wh_out is None:
            raise NotAchievedException("No REM records")
        if land_wh_out < 0.9 * land_wh_home:
            raise NotAchievedException("REM.LandWh %.1f inside the radius, %.1f above home" % (land_wh_out, land_wh_home))

    def return_energy_monitor_destination(self, mode, params={}, rtl_landing=False):
        '''check REM keeps pricing the destination a return mode chose on
        entry when a closer rally point appears'''
        self.set_parameters({
            "REM_ENABLE": 1,
            "BATT_MONITOR": 4,
            "RALLY_INCL_HOME": 0,
            "RALLY_LIMIT_KM": 0,
        })
        self.set_parameters(params)
        self.reboot_sitl()

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 2000, 0, 100),
        ])
        self.wait_current_waypoint(2, timeout=180)
        self.wait_distance_to_home(1500, 2100, timeout=120)

        # the return heads home, and keeps going there when a closer
        # rally point appears
        return_time_us = self.get_sim_time() * 1e6
        self.change_mode(mode)
        self.delay_sim_time(5, reason="return home")
        home = self.home_position_as_location()
        rally_loc = self.offset_location_ne(home, 700, 0)
        rally_loc.set_alt_m(100, AltFrame.ABOVE_HOME)
        self.upload_rally_points_from_locations([rally_loc])
        rally_time_us = self.get_sim_time() * 1e6
        self.delay_sim_time(10, reason="estimate the return with a rally point")
        self.wait_disarmed(timeout=300)

        # REM.Dist must follow home, as the return does, not the rally point
        dfreader = self.dfreader_for_current_onboard_log()
        pos = None
        checked = 0
        land_wh_before = None
        while checked < 5:
            m = dfreader.recv_match(type=['POS', 'REM'])
            if m is None:
                break
            if m.get_type() == 'POS':
                pos = m
                continue
            if m.TimeUS < return_time_us:
                land_wh_before = m.LandWh
            if pos is None or m.TimeUS < rally_time_us + 2e6:
                continue
            if rtl_landing and m.LandWh < 1.3 * land_wh_before:
                raise NotAchievedException("REM.LandWh %.1f in RTL, %.1f before it" % (m.LandWh, land_wh_before))
            here = Location.latlon_only(pos.Lat, pos.Lng)
            to_rally = self.get_distance(here, rally_loc)
            to_home = self.get_distance(here, home)
            if abs(m.Dist - to_home) > 20 or abs(m.Dist - to_rally) < 100:
                raise NotAchievedException("REM.Dist %.0fm, rally %.0fm, home %.0fm" % (m.Dist, to_rally, to_home))
            checked += 1
        if checked == 0:
            raise NotAchievedException("No REM records after uploading the rally point")

    def tests(self):
        '''return list of all tests'''
        ret = []
        ret.extend(self.tests1a())
        ret.extend(self.tests1b())
        ret.extend(self.tests1c())
        return ret

    def tests1a(self):
        '''return list of all tests'''
        ret = super(AutoTestQuadPlane, self).tests()
        ret.extend([
            self.FwdThrInVTOL,
            self.AirMode,
            self.TestMotorMask,
            self.ParameterChecks,
            self.TestLogDownload,
            self.QRTLDistanceHandoff,
            self.QRTLRadiusHandoffFromHover,
            self.QRTLInsideRadiusStaysVTOL,
            self.QRTLGradualAltDescent,
            self.QAssist,
            self.SLTTransition,
            self.CopterTailsitterTransition,
            self.CopterTailsitter,
            self.ICEngine,
            self.ICEngineMission,
            self.MAV_CMD_DO_ENGINE_CONTROL,
            self.BootInAUTO,
            self.MAV_CMD_NAV_LOITER_TO_ALT,
            self.LoiterAltQLand,
            self.LoiterAltQLandLoiterAltControl,
            self.VTOLLandSpiral,
            self.ShipLanding,
            Test(self.MotorTest, kwargs={  # tests motors 4 and 2
                "mot1_servo_chan": 8,  # quad-x second motor cw from f-r
                "mot4_servo_chan": 6,  # quad-x third motor cw from f-r
                "wait_finish_text": False,
                "quadplane": True,
            }),
            self.RCDisableAirspeedUse,
            self.mission_MAV_CMD_DO_VTOL_TRANSITION,
            self.mavlink_MAV_CMD_DO_VTOL_TRANSITION,
            self.MAV_CMD_NAV_TAKEOFF,
            self.Q_GUIDED_MODE,
            self.DCMClimbRate,
            self.RTLPauseTime,
            self.DoRepositionTerrain,
            self.DoRepositionTerrain2,
            self.SimBatteryResistance,
            self.FastInvertedRecovery,
            self.RudderArmedTakeoffRequiresNeutralThrottle,
            self.VTOLTakeoffNoTailHold,
            self.TerrainAvoidAppletPitching,
            self.MAVFTPBadReadOffset,
            self.FenceRelativeToHomeMaxAlt,
            self.FenceRelativeToHomeCliff,
            self.FenceRelativeToOriginMinAlt,
            self.FenceRelativeToOriginMaxAltHomeAbove,
            self.FenceRelativeToOriginMinAltHomeAbove,
            self.CompassLearnCopyFromEKFAffinity,
            self.ReturnEnergyMonitor,
            self.ReturnEnergyMonitorRecovery,
            self.ReturnEnergyMonitorNoAirspeedControl,
            self.ReturnEnergyMonitorNoAirspeedControlBattComp,
            self.ReturnEnergyMonitorNoAirspeedControlWind,
            self.ReturnEnergyMonitorZeroRadius,
            self.ReturnEnergyMonitorVoltageOnly,
            self.ReturnEnergyMonitorVoltageLost,
            self.ReturnEnergyMonitorNoCruisePower,
            self.ReturnEnergyMonitorPauseTime,
            self.ReturnEnergyMonitorForcedAssist,
            self.ReturnEnergyMonitorGlide,
            self.ReturnEnergyMonitorUpdraft,
            self.ReturnEnergyMonitorQRTLDestination,
            self.ReturnEnergyMonitorRTLDestination,
            self.ReturnEnergyMonitorQuickRearm,
            self.ReturnEnergyMonitorUnhealthy,
            self.ReturnEnergyMonitorCurrentLost,
            self.ReturnEnergyMonitorLateVoltage,
            self.ReturnEnergyMonitorRTLApproach,
            self.ReturnEnergyMonitorHighHover,
            self.ReturnEnergyMonitorLowHover,
            self.ReturnEnergyMonitorLandOverride,
            self.ReturnEnergyMonitorEnableInHover,
            self.ReturnEnergyMonitorLossWhileDisabled,
        ])
        return ret

    def tests1b(self):
        '''return list of all tests'''
        ret = ([
            self.FenceRelativePreArms,
            self.FenceRelativeToHomeMinAlt,
            self.FenceRelativeToOriginMaxAlt,
            self.FenceRelativeToAMSLMinAlt,
            self.FenceRelativeToTerrainMaxAlt,
            self.FenceRelativeToTerrainMinAlt,
            # anomalous: ~9 minutes on CI against ~20s on a desktop; to be investigated
            self.CircuitStatusScript,
        ])
        return ret

    def tests1c(self):
        '''return list of all tests'''
        ret = ([
            # first, on a fresh SITL: straight after PilotYaw it failed to level 5 times in 10
            # (PR #33628 fixes the underlying AutoTune level-timeout race)
            self.QAUTOTUNE,
            self.QAUTOTUNEYawRepoint,
            self.AHRSSwitchBackendResets,
            self.PilotYaw,
            self.TestLogDownloadWrap,
            self.EXTENDED_SYS_STATE,
            self.QRTLGradualAltDescentTerrain,
            self.Mission,
            self.Weathervane,
            self.GyroFFT,
            self.StoppedMotorVibration,
            self.Tailsitter,
            self.TailsitterTransition,
            self.ICEngineRPMGovernor,
            self.MidAirDisarmDisallowed,
            self.GUIDEDToAUTO,
            self.Ship,
            self.WindEstimateConsistency,
            self.VTOLQuicktune,
            self.VTOLQuicktune_CPP,
            self.PrecisionLanding,
            self.TransitionMinThrottle,
            self.BackTransitionMinThrottle,
            self.VTOLApproachRadiusHighAltitude,
            self.RTL_AUTOLAND_1,  # as in fly-home then go to landing sequence
            self.RTL_AUTOLAND_1_FROM_GUIDED,  # as in fly-home then go to landing sequence
            self.VTOLLandGoAround,
            self.AHRSFlyForwardFlag,
            self.QLoiterRecovery,
            self.CruiseRecovery,
            self.RudderArmingWithARMING_CHECK_THROTTLEUnset,
            self.ScriptedArmingChecksApplet,
            self.TerrainAvoidApplet,
            self.TakeoffCheck,
            self.FenceRelativeToHomeMaxAltOriginAbove,
            self.FenceRelativeToHomeMinAltOriginAbove,
            self.FenceRelativeToAMSLMaxAlt,
            self.FenceRelativeToAMSLCliff,
            self.PlaneWindFailsafe,
            self.HighServoFunctionDefault,
            self.WPSpdChange,
            self.TECSThrSpikeOnModeChange,
            self.AVAILABLE_MODES,
            self.ATTITUDE_TARGET,
            self.PID_TUNING_VTOL,
            self.HIGH_LATENCY2_VTOL,
            self.VTOLCommandRejections,
            self.LANDING_TARGET,
            self.BatteryFailsafeLandAUTORefused,
            self.QHoverPilotDescentSpeed,
            self.TiltrotorTransitionYawTarget,
            self.TiltrotorVectoringRoll,
            self.KalaupapaCanyonRun,
            self.VTOLMissionItemTypes,
        ])
        return ret


class AutoTestQuadPlaneTests1a(AutoTestQuadPlane):
    def tests(self):
        return self.tests1a()


class AutoTestQuadPlaneTests1b(AutoTestQuadPlane):
    def tests(self):
        return self.tests1b()


class AutoTestQuadPlaneTests1c(AutoTestQuadPlane):
    def tests(self):
        return self.tests1c()
