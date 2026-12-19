#!/usr/bin/env python3

# AP_FLAKE8_CLEAN

"""Run CubeOrangePlus QuadPlane with a failing microSD card.

The card fails in one of five ways, emulated by AP_STM32H7_SDMMC: reads
never return data (read), writes are never taken (write), no command is
answered (unresponsive), none is at full clock speed (slowdown), or none is
until 1400 ms after the first (slow-start). The firmware must give up on the card and keep running instead of waiting for it
forever.

boot-read            the card fails from power-up; the vehicle must finish
boot-write           booting at most 15 s later than with a working card,
boot-unresponsive    keep running, and report nothing a boot with a working
                     card doesn't, apart from what needs the card (logging,
                     scripts, terrain)
boot-slowdown        the card works only with BRD_SD_SLOWDOWN set; as above,
                     and the message interval files on it must be used
boot-slow-start      the card answers only 1400 ms after it is first used; as
                     for boot-slowdown
crashdump-working-card
                     the firmware crashes; after the reboot arming must be
                     refused until the crash dump on the card is acknowledged
crashdump-failing-card
                     as above, then the card stops answering; the dump must
                     still refuse arming, and an acknowledgement must be kept
                     while the card is gone and when it comes back
crashdump-dead-card  the card stops answering just before the firmware
                     crashes; the vehicle must still reboot, report the crash
                     and refuse arming, though there is no dump
ground-write         the card stops taking data while the vehicle logs on the
                     ground; log list requests must not stall the main loop
                     for over 10 s, report a deadlock or cause a reboot
flight-read          the card fails during a VTOL flight; the vehicle lands,
flight-write         keeps its main loop running throughout, and still
flight-unresponsive  answers a log list request after landing
"""

import argparse
import os
import re
import struct
import subprocess
import sys
import time

from pathlib import Path

from pyfatfs.PyFatFS import PyFatFS
from pymavlink import mavutil

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import fat_image  # noqa: E402
import test_crashdump  # noqa: E402
import test_mission as common  # noqa: E402
import test_physics_flight as flight  # noqa: E402

from launch import MONITOR_COMMAND_ERROR_RE  # noqa: E402
from launch import MonitorClient  # noqa: E402

# boot scenario: run.py --sdcard-fault value
BOOT_SCENARIOS = {
    'boot-read': 'read',
    'boot-write': 'write',
    'boot-unresponsive': 'unresponsive',
    'boot-slow-start': 'slow-start',
    'boot-slowdown': 'fast-clock',
}
# flight scenario: AP_STM32H7_SDMMC property switched on in flight
FLIGHT_SCENARIOS = {
    'flight-read': 'ReadFault',
    'flight-write': 'WriteFault',
    'flight-unresponsive': 'Unresponsive',
}
CRASHDUMP_SCENARIOS = (
    'crashdump-working-card',
    'crashdump-failing-card',
    'crashdump-dead-card',
)
GROUND_FAULT_SCENARIO = 'ground-write'
SCENARIOS = (list(BOOT_SCENARIOS) + list(CRASHDUMP_SCENARIOS) +
             [GROUND_FAULT_SCENARIO] + list(FLIGHT_SCENARIOS))
# vehicle time to keep requesting the log list once the card failed
GROUND_FAULT_MS = 60000
LOG_LIST_INTERVAL_MS = 2000
# extra boot time allowed over a boot with a working card
MAX_EXTRA_BOOT_MS = 15000
# vehicle time to keep watching after boot completes; prearm failures are
# reported every 30 s
RUN_AFTER_READY_MS = 65000
# boot texts of this severity or worse are compared with a working card boot
COMPARED_SEVERITY = mavutil.mavlink.MAV_SEVERITY_WARNING
# texts and health bits a boot without a working card may add
CARD_TEXT_RE = re.compile(r'/APM|[Ll]og|Scripting|Lua|[Tt]errain')
CARD_HEALTH_BITS = (mavutil.mavlink.MAV_SYS_STATUS_LOGGING |
                    mavutil.mavlink.MAV_SYS_STATUS_TERRAIN |
                    mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)
FAILURE_TEXTS = (
    # the main loop blocked on a lock held by the thread retrying the card
    'CRITICAL Deadlock',
    'Internal Errors',
)
# slows the card clock below the limit of the fast-clock fault
SD_SLOWDOWN = 8
# a message that is in no stream, so only an interval file makes it periodic
INTERVAL_FILE_MESSAGE_ID = mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION
INTERVAL_FILE_LINE = '%u 1000\n' % INTERVAL_FILE_MESSAGE_ID
MIN_INTERVAL_FILE_MESSAGES = 10
# vehicle time by which a boot has completed, with or without a card
BOOTED_MS = 25000
# vehicle time for the firmware to notice that the card failed or came back
CARD_CHANGE_MS = 15000
TAKEOFF_ALTITUDE = 40
FAULT_ALTITUDE = 10
# longest gap between ATTITUDE messages, which the main loop sends; a main
# loop blocked on the card shows up as a gap
MAX_FLIGHT_GAP_MS = 1000
# once disarmed, the main loop may remount the card itself, which
# AP_Filesystem_FATFS allows to take seconds (EXPECT_DELAY_MS)
MAX_GROUND_GAP_MS = 10000
ATTITUDE_RATE_HZ = 10
# vehicle time to keep watching after landing and requesting the log list
AFTER_LANDING_MS = 20000


def monitor(client, command):
    response = client.command(command, timeout=15)
    if MONITOR_COMMAND_ERROR_RE.search(response):
        raise RuntimeError('%s: %s' % (command, response.strip()))
    return response


def connect_monitor(client, renode, log_path, deadline):
    while True:
        try:
            client.connect()
            return
        except (OSError, TimeoutError):
            client.close()
            common.check_process(renode, log_path)
            if time.monotonic() >= deadline:
                raise
            time.sleep(0.5)


def check_fault_triggered(client, name):
    if 'True' not in monitor(client, 'sysbus.sdmmc FaultTriggered'):
        raise RuntimeError('%s: the firmware never ran into the card fault' % name)


def check_texts(name, texts):
    failures = [text for text in texts
                if any(failure in text for failure in FAILURE_TEXTS)]
    if failures:
        raise RuntimeError('%s: %s' % (name, failures[0]))


def add_interval_files(state_dir):
    '''Put message interval files on the card. The channel number depends on
    the board's serial ports, so cover all of them.'''
    with PyFatFS(str(state_dir / 'sdcard.img')) as filesystem:
        for channel in range(8):
            filesystem.writetext('/message-intervals-chan%u.txt' % channel,
                                 INTERVAL_FILE_LINE)


def start_boot(args, root, state_dir, log_path, fault=None, options=()):
    '''Start the firmware and return the Renode process, its MAVLink port
    and its monitor port.'''
    uart_port = common.unused_tcp_port()
    monitor_port = common.unused_tcp_port()
    while monitor_port == uart_port:
        monitor_port = common.unused_tcp_port()
    command = [
        sys.executable, str(root / 'Tools' / 'renode' / 'run.py'),
        'CubeOrangePlus',
        '--vehicle', 'arduplane',
        '--firmware', str(args.firmware),
        '--state-dir', str(state_dir),
        '--uart-port', str(uart_port),
        '--port', str(monitor_port),
        '--unthrottled',
        *options,
    ]
    if fault is not None:
        command += ['--sdcard-fault', fault]
    if args.renode:
        command += ['--renode', args.renode]
    with log_path.open('w') as log:
        renode = subprocess.Popen(
            command, cwd=root, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
    return renode, uart_port, monitor_port


def run_boot(args, root, name, output_dir, fault, state_dir=None):
    '''Boot with the given card fault (None: working card) and return what
    the vehicle reported: compared texts, the final sensor health, when boot
    completed, the longest main loop gap and how many of the message in the
    interval files arrived. A boot with a working card leaves
    BRD_SD_SLOWDOWN set in its state directory.'''
    if state_dir is None:
        state_dir = output_dir / name
        state_dir.mkdir(parents=True)
    log_path = output_dir / ('%s-renode.log' % name)
    deadline = time.monotonic() + args.timeout
    renode, uart_port, monitor_port = start_boot(
        args, root, state_dir, log_path, fault)
    connection = None
    client = MonitorClient('127.0.0.1', monitor_port)
    try:
        connection = common.connect_mavlink(uart_port, renode, log_path, deadline)
        connection.setup_logfile(str(output_dir / ('%s.tlog' % name)))
        connection.mav.request_data_stream_send(
            connection.target_system, connection.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
        connection.mav.request_data_stream_send(
            connection.target_system, connection.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, ATTITUDE_RATE_HZ, 1)
        watch = FlightWatch(name)
        watch.max_gap_ms = MAX_GROUND_GAP_MS
        texts = set()
        ready = False
        ready_ms = None
        sys_status = None
        interval_file_messages = 0
        while ready_ms is None or watch.last_boot_ms < ready_ms + RUN_AFTER_READY_MS:
            message = common.recv_match(
                connection, renode, log_path,
                ['STATUSTEXT', 'SYS_STATUS', 'ATTITUDE', 'SYSTEM_TIME',
                 'AUTOPILOT_VERSION'], deadline)
            if message.get_type() == 'STATUSTEXT':
                if message.severity <= COMPARED_SEVERITY:
                    texts.add(re.sub(r'[0-9][0-9.]*', '#', message.text))
                if 'ArduPilot Ready' in message.text:
                    if ready:
                        raise RuntimeError('%s: vehicle rebooted after boot completed' % name)
                    ready = True
                    # setup may delay telemetry; watch the main loop from here
                    watch.last_attitude_ms = None
            elif message.get_type() == 'SYS_STATUS':
                sys_status = message
            elif message.get_type() == 'AUTOPILOT_VERSION':
                interval_file_messages += 1
            watch.update(message)
            if ready and ready_ms is None and hasattr(message, 'time_boot_ms'):
                # the text has no timestamp, and may be the first message sent
                ready_ms = message.time_boot_ms
                print('%s: boot completed at %u ms' % (name, ready_ms), flush=True)
        if sys_status is None:
            raise RuntimeError('%s: no SYS_STATUS received' % name)
        if fault is not None:
            connect_monitor(client, renode, log_path, deadline)
            check_fault_triggered(client, name)
        else:
            common.set_parameter(connection, renode, log_path,
                                 'BRD_SD_SLOWDOWN', SD_SLOWDOWN, timeout=60)
            # parameters are saved to FRAM in the background
            saved_ms = watch.last_boot_ms + 5000
            while watch.last_boot_ms < saved_ms:
                watch.update(common.recv_match(
                    connection, renode, log_path, ['ATTITUDE', 'STATUSTEXT'], deadline))
        unhealthy = (sys_status.onboard_control_sensors_enabled &
                     ~sys_status.onboard_control_sensors_health)
        return (texts, unhealthy, ready_ms, watch.max_attitude_gap_ms,
                interval_file_messages)
    finally:
        client.close()
        if connection is not None:
            connection.close()
        common.stop_process_group(renode)


def run_boot_scenario(args, root, name, output_dir, reference):
    state_dir = None
    if name == 'boot-slowdown':
        # boot again with the parameters and card of the working card boot
        state_dir = output_dir / 'boot-working-card'
        add_interval_files(state_dir)
    elif name == 'boot-slow-start':
        # a new card, as run.py creates it, and default parameters
        state_dir = output_dir / name
        fat_image.create_image(state_dir / 'sdcard.img', 512 * 1024 * 1024,
                               sectors_per_cluster=8)
        add_interval_files(state_dir)
    texts, unhealthy, ready_ms, max_gap_ms, interval_file_messages = run_boot(
        args, root, name, output_dir, BOOT_SCENARIOS[name], state_dir)
    reference_texts, reference_unhealthy, reference_ready_ms = reference
    if ready_ms > reference_ready_ms + MAX_EXTRA_BOOT_MS:
        raise RuntimeError('%s: boot took %u ms, %u ms with a working card' %
                           (name, ready_ms, reference_ready_ms))
    new_texts = sorted(text for text in texts - reference_texts
                       if not CARD_TEXT_RE.search(text))
    if new_texts:
        raise RuntimeError('%s: reported %s' % (name, new_texts))
    new_unhealthy = unhealthy & ~reference_unhealthy & ~CARD_HEALTH_BITS
    if new_unhealthy:
        raise RuntimeError('%s: sensors unhealthy that are healthy with a '
                           'working card: 0x%x' % (name, new_unhealthy))
    if (name in ('boot-slowdown', 'boot-slow-start') and
            interval_file_messages < MIN_INTERVAL_FILE_MESSAGES):
        raise RuntimeError('%s: the message interval files were not used, the '
                           'card was mounted too late' % name)
    print('%s: passed, boot %u ms (%u ms with a working card), longest main '
          'loop gap %u ms' % (name, ready_ms, reference_ready_ms, max_gap_ms),
          flush=True)


class CrashdumpVehicle:
    '''A vehicle that can be crashed, with its MAVLink and monitor
    connections.'''

    def __init__(self, args, root, name, output_dir):
        state_dir = output_dir / name
        state_dir.mkdir(parents=True)
        self.name = name
        self.log_path = output_dir / ('%s-renode.log' % name)
        self.deadline = time.monotonic() + args.timeout
        self.boot_ms = 0
        self.connection = None
        # after a crash the firmware waits for the watchdog to reset it
        self.renode, self.uart_port, monitor_port = start_boot(
            args, root, state_dir, self.log_path,
            options=['--watchdog'])
        self.client = MonitorClient('127.0.0.1', monitor_port)

    def close(self):
        self.client.close()
        if self.connection is not None:
            self.connection.close()
        common.stop_process_group(self.renode)

    def connect(self):
        self.connection = common.connect_mavlink(
            self.uart_port, self.renode, self.log_path, self.deadline)
        self.connection.mav.request_data_stream_send(
            self.connection.target_system, self.connection.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 2, 1)

    def recv(self, types, deadline=None):
        message = common.recv_match(
            self.connection, self.renode, self.log_path,
            types + ['SYSTEM_TIME'], deadline or self.deadline)
        if message.get_type() == 'SYSTEM_TIME':
            self.boot_ms = message.time_boot_ms
        elif message.get_type() == 'STATUSTEXT':
            print('vehicle: %s' % message.text, flush=True)
        return message

    def run_until(self, boot_ms):
        while self.boot_ms < boot_ms:
            self.recv(['STATUSTEXT'])

    def crash(self):
        '''Crash the firmware and reconnect once it has rebooted.'''
        crashed_ms = self.boot_ms
        test_crashdump.send_crashdump(self.connection, 'hardfault')
        while time.monotonic() < self.deadline:
            # the connection doesn't recover reliably from a reboot
            time.sleep(1)
            self.connection.close()
            self.connect()
            try:
                while self.recv([], time.monotonic() + 20).get_type() != 'SYSTEM_TIME':
                    pass
            except RuntimeError:
                common.check_process(self.renode, self.log_path)
                continue
            if self.boot_ms < crashed_ms:
                print('%s: rebooted after the crash' % self.name, flush=True)
                return
        raise RuntimeError('%s: no reboot after the crash' % self.name)

    def set_card_unresponsive(self, unresponsive):
        monitor(self.client, 'sysbus.sdmmc Unresponsive %s' % str(unresponsive).lower())

    def acknowledge_dump(self):
        common.set_parameter(self.connection, self.renode, self.log_path,
                             'ARMING_CRSDP_IGN', 1, timeout=60)

    def dump_acknowledged(self):
        self.connection.mav.param_request_read_send(
            self.connection.target_system, self.connection.target_component,
            b'ARMING_CRSDP_IGN', -1)
        while True:
            message = self.recv(['PARAM_VALUE'])
            if (message.get_type() == 'PARAM_VALUE' and
                    message.param_id == 'ARMING_CRSDP_IGN'):
                return message.param_value == 1

    def arming_texts(self):
        '''Try to arm and return the texts sent in response.'''
        self.connection.mav.command_long_send(
            self.connection.target_system, self.connection.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        texts = []
        end_ms = self.boot_ms + 5000
        while self.boot_ms < end_ms:
            message = self.recv(['STATUSTEXT'])
            if message.get_type() == 'STATUSTEXT':
                texts.append(message.text)
        return texts

    def dump_refuses_arming(self):
        return 'Arm: ' + test_crashdump.CRASHDUMP_TEXT in self.arming_texts()

    def dump_only_warns(self):
        '''An acknowledged dump is still reported, but not as a failed check.'''
        texts = self.arming_texts()
        return (test_crashdump.CRASHDUMP_TEXT in texts and
                'Arm: ' + test_crashdump.CRASHDUMP_TEXT not in texts)

    def dump_readable(self):
        '''Open the dump on the card with MAVLink FTP.'''
        open_file_ro = 4
        path = b'/APM/CrashDump.DAT'
        # sequence, session, opcode, size, requested opcode, burst, pad, offset
        request = struct.pack('<HBBBBBBI', 1, 0, open_file_ro, len(path), 0, 0, 0, 0) + path
        self.connection.mav.file_transfer_protocol_send(
            0, self.connection.target_system, self.connection.target_component,
            request.ljust(251, b'\0'))
        ack = 128
        end_ms = self.boot_ms + CARD_CHANGE_MS
        while self.boot_ms < end_ms:
            message = self.recv(['FILE_TRANSFER_PROTOCOL'])
            if message.get_type() == 'FILE_TRANSFER_PROTOCOL':
                return message.payload[3] == ack and message.payload[5] == open_file_ro
        return False


def check_dump(vehicle, name, check):
    check(not any(test_crashdump.CRASHDUMP_TEXT in text for text in vehicle.arming_texts()),
          'dump reported before the crash')
    vehicle.crash()
    vehicle.run_until(BOOTED_MS)
    check(vehicle.dump_refuses_arming(), 'dump does not refuse arming after the crash')
    if name == 'crashdump-failing-card':
        vehicle.set_card_unresponsive(True)
        vehicle.run_until(vehicle.boot_ms + CARD_CHANGE_MS)
        check_fault_triggered(vehicle.client, name)
        check(vehicle.dump_refuses_arming(),
              'dump does not refuse arming once the card failed')
    vehicle.acknowledge_dump()
    vehicle.run_until(vehicle.boot_ms + CARD_CHANGE_MS)
    check(vehicle.dump_acknowledged(), 'acknowledgement lost')
    check(vehicle.dump_only_warns(), 'acknowledged dump not reported as a warning')
    if name == 'crashdump-failing-card':
        vehicle.set_card_unresponsive(False)
        vehicle.run_until(vehicle.boot_ms + CARD_CHANGE_MS)
        # the dump size is kept in memory, so check the card itself
        check(vehicle.dump_readable(), 'dump not readable when the card came back')
        check(vehicle.dump_acknowledged(),
              'acknowledgement lost when the card came back')
        check(vehicle.dump_only_warns(),
              'dump not reported as a warning when the card came back')


def run_crashdump_scenario(args, root, name, output_dir):
    failures = []

    def check(passed, failure):
        if not passed:
            print('%s: %s' % (name, failure), flush=True)
            failures.append(failure)

    vehicle = CrashdumpVehicle(args, root, name, output_dir)
    try:
        vehicle.connect()
        vehicle.run_until(BOOTED_MS)
        connect_monitor(vehicle.client, vehicle.renode, vehicle.log_path, vehicle.deadline)
        if name == 'crashdump-dead-card':
            vehicle.set_card_unresponsive(True)
            vehicle.crash()
            vehicle.run_until(BOOTED_MS)
            check_fault_triggered(vehicle.client, name)
            # the crash is reported every 10 s
            texts = vehicle.arming_texts() + vehicle.arming_texts() + vehicle.arming_texts()
            check(any(text.startswith('WDG:') for text in texts), 'crash not reported')
            check(any(text.startswith('Arm: Internal errors') for text in texts),
                  'arming not refused after the crash')
        else:
            check_dump(vehicle, name, check)
    finally:
        vehicle.close()
    if failures:
        raise RuntimeError('%s: %s' % (name, ', '.join(failures)))
    print('%s: passed' % name, flush=True)


def run_ground_fault_scenario(args, root, name, output_dir):
    vehicle = CrashdumpVehicle(args, root, name, output_dir)
    try:
        vehicle.connect()
        vehicle.run_until(BOOTED_MS)
        # keep the logger writing to the card
        common.set_parameter(vehicle.connection, vehicle.renode, vehicle.log_path,
                             'LOG_DISARMED', 1, timeout=60)
        vehicle.connection.mav.request_data_stream_send(
            vehicle.connection.target_system, vehicle.connection.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, ATTITUDE_RATE_HZ, 1)
        vehicle.run_until(vehicle.boot_ms + 10000)
        connect_monitor(vehicle.client, vehicle.renode, vehicle.log_path, vehicle.deadline)
        watch = FlightWatch(name)
        watch.max_gap_ms = MAX_GROUND_GAP_MS
        monitor(vehicle.client, 'sysbus.sdmmc WriteFault true')
        end_ms = vehicle.boot_ms + GROUND_FAULT_MS
        next_request_ms = vehicle.boot_ms
        while vehicle.boot_ms < end_ms:
            if vehicle.boot_ms >= next_request_ms:
                next_request_ms = vehicle.boot_ms + LOG_LIST_INTERVAL_MS
                vehicle.connection.mav.log_request_list_send(
                    vehicle.connection.target_system,
                    vehicle.connection.target_component, 0, 0xFFFF)
            message = vehicle.recv(['STATUSTEXT', 'ATTITUDE'])
            if message.get_type() == 'STATUSTEXT':
                check_texts(name, [message.text])
            else:
                watch.update(message)
        check_fault_triggered(vehicle.client, name)
    finally:
        vehicle.close()
    print('%s: passed, longest main loop gap %u ms' % (
        name, watch.max_attitude_gap_ms), flush=True)


def vtol_hop_items(home_lat, home_lon):
    frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    return [
        (frame, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
         0, 1, 0, 0, 0, 0, home_lat, home_lon, 0),
        (frame, mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF,
         0, 1, 0, 0, 0, float('nan'), home_lat, home_lon, TAKEOFF_ALTITUDE),
        (frame, mavutil.mavlink.MAV_CMD_NAV_VTOL_LAND,
         0, 1, 0, 0, 0, 1, home_lat, home_lon, 0),
    ]


class FlightWatch:
    '''Checks that the main loop keeps running and the vehicle never reboots.'''

    def __init__(self, name):
        self.name = name
        self.last_attitude_ms = None
        self.max_attitude_gap_ms = 0
        self.max_gap_ms = MAX_FLIGHT_GAP_MS
        self.last_boot_ms = 0

    def update(self, message):
        message_type = message.get_type()
        if message_type == 'STATUSTEXT':
            print('vehicle: %s' % message.text, flush=True)
            check_texts(self.name, [message.text])
            return
        boot_ms = getattr(message, 'time_boot_ms', None)
        if boot_ms is None:
            return
        if boot_ms + 5000 < self.last_boot_ms:
            raise RuntimeError('%s: vehicle rebooted, time_boot_ms went %u -> %u' %
                               (self.name, self.last_boot_ms, boot_ms))
        self.last_boot_ms = max(self.last_boot_ms, boot_ms)
        if self.last_attitude_ms is None:
            self.last_attitude_ms = boot_ms
        # checked on every timestamped message, so that ATTITUDE never
        # arriving or stopping for good is also a stall
        gap = boot_ms - self.last_attitude_ms
        if gap > self.max_gap_ms:
            raise RuntimeError('%s: main loop stalled for %u ms at %u ms' %
                               (self.name, gap, boot_ms))
        if message_type == 'ATTITUDE':
            self.max_attitude_gap_ms = max(self.max_attitude_gap_ms, gap)
            self.last_attitude_ms = boot_ms


def run_flight_scenario(args, root, name, output_dir):
    run_dir = output_dir / name
    state_dir = run_dir / 'state'
    state_dir.mkdir(parents=True)
    physics_log = run_dir / 'physics.log'
    renode_log = run_dir / 'renode.log'
    physics_port = common.unused_tcp_port()
    uart_port = common.unused_tcp_port()
    monitor_port = common.unused_tcp_port()
    while len({physics_port, uart_port, monitor_port}) != 3:
        monitor_port = common.unused_tcp_port()
    with physics_log.open('w') as log:
        physics = subprocess.Popen(
            [str(args.physics), '--physics-port', str(physics_port),
             '--model', 'quadplane'],
            cwd=root, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
    renode = None
    connection = None
    client = MonitorClient('127.0.0.1', monitor_port)
    try:
        flight.wait_for_sidecar(physics, physics_log, physics_port)
        command = [
            sys.executable, str(root / 'Tools' / 'renode' / 'run.py'),
            'CubeOrangePlus',
            '--vehicle', 'arduplane',
            '--firmware', str(args.firmware),
            '--state-dir', str(state_dir),
            '--uart-port', str(uart_port),
            '--port', str(monitor_port),
            '--can',
            '--device', '{"device":"ublox-gps","port":"SERIAL2"}',
            '--device', '{"device":"ms4525-airspeed","port":"I2C1"}',
            '--exec', 'sysbus.physics Connect %u "quadplane" %.7f %.7f %.1f %.1f %u' % (
                physics_port, *flight.CANBERRA, flight.PHYSICS_RATE_HZ),
            '--unthrottled',
        ]
        if args.renode:
            command += ['--renode', args.renode]
        env = os.environ.copy()
        env['XDG_CONFIG_HOME'] = str(state_dir)
        env['TMPDIR'] = str(state_dir)
        with renode_log.open('w') as log:
            renode = subprocess.Popen(
                command, cwd=root, env=env, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.monotonic() + args.timeout
        connection = common.connect_mavlink(uart_port, renode, renode_log, deadline)
        connection.setup_logfile(str(run_dir / 'flight.tlog'))
        connection.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, 0)
        connection.mav.request_data_stream_send(
            connection.target_system, connection.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 2, 1)
        home = flight.wait_ready(
            connection, renode, renode_log, physics, physics_log, deadline)
        home_lat = home.lat * 1.0e-7
        home_lon = home.lon * 1.0e-7
        connection.mav.request_data_stream_send(
            connection.target_system, connection.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, ATTITUDE_RATE_HZ, 1)
        common.upload_mission(
            connection, renode, renode_log, vtol_hop_items(home_lat, home_lon))
        connection.mav.mission_set_current_send(
            connection.target_system, connection.target_component, 1)
        common.set_mode(connection, renode, renode_log, 'AUTO')
        common.send_command(
            connection, renode, renode_log,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            (1, common.FORCE_ARM_MAGIC))
        print('%s: VTOL takeoff' % name, flush=True)
        connect_monitor(client, renode, renode_log, deadline)

        watch = FlightWatch(name)
        was_armed = False
        fault_injected = False
        max_altitude = 0.0
        final_position = None
        while True:
            message = flight.recv_any(
                connection, renode, renode_log, physics, physics_log, deadline)
            watch.update(message)
            message_type = message.get_type()
            if message_type == 'GLOBAL_POSITION_INT':
                final_position = message
                altitude = message.relative_alt * 0.001
                max_altitude = max(max_altitude, altitude)
                if not fault_injected and was_armed and altitude >= FAULT_ALTITUDE:
                    monitor(client, 'sysbus.sdmmc %s true' % FLIGHT_SCENARIOS[name])
                    fault_injected = True
                    print('%s: card failed at %.1f m' % (name, altitude), flush=True)
            elif message_type == 'HEARTBEAT':
                armed = flight.is_armed(message)
                was_armed |= armed
                if was_armed and not armed:
                    break
        if not fault_injected:
            raise RuntimeError('%s: landed before reaching %u m' % (name, FAULT_ALTITUDE))
        if final_position is None:
            raise RuntimeError('%s: landed without position telemetry' % name)
        distance = common.distance_metres(
            home_lat, home_lon,
            final_position.lat * 1.0e-7, final_position.lon * 1.0e-7)
        if (max_altitude < TAKEOFF_ALTITUDE - 5 or distance > 10 or
                abs(final_position.relative_alt * 0.001) > 1):
            raise RuntimeError(
                '%s: flight not completed: max altitude %.1f m, landed %.1f m '
                'from home at %.1f m' % (
                    name, max_altitude, distance,
                    final_position.relative_alt * 0.001))
        print('%s: landed %.1f m from home' % (name, distance), flush=True)

        flight_gap_ms = watch.max_attitude_gap_ms
        # once disarmed the main loop may use the filesystem again
        watch.max_gap_ms = MAX_GROUND_GAP_MS
        connection.mav.log_request_list_send(
            connection.target_system, connection.target_component, 0, 0xFFFF)
        landed_ms = watch.last_boot_ms
        log_list_answered = False
        while watch.last_boot_ms < landed_ms + AFTER_LANDING_MS:
            message = flight.recv_any(
                connection, renode, renode_log, physics, physics_log, deadline)
            watch.update(message)
            log_list_answered |= message.get_type() == 'LOG_ENTRY'
        check_fault_triggered(client, name)
        if not log_list_answered:
            raise RuntimeError('%s: log list request not answered' % name)
        print('%s: passed, longest main loop gap %u ms in flight, %u ms '
              'after landing' % (name, flight_gap_ms, watch.max_attitude_gap_ms),
              flush=True)
    finally:
        client.close()
        if connection is not None:
            connection.close()
        if renode is not None:
            common.stop_process_group(renode)
        common.stop_process_group(physics)


def main():
    root = Path(__file__).resolve().parents[3]
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('scenario', nargs='*',
                        help='scenarios to run: %s (default: all)' %
                        ', '.join(SCENARIOS))
    parser.add_argument('--renode', help='Renode executable')
    parser.add_argument(
        '--firmware', type=Path,
        default=root / 'build' / 'CubeOrangePlus' / 'bin' / 'arduplane',
        help='CubeOrangePlus ArduPlane ELF built with '
             'CubeOrangePlus-quadplane.parm defaults')
    parser.add_argument(
        '--physics', type=Path,
        default=root / 'build' / 'sitl' / 'tool' / 'renode-physics',
        help='physics sidecar for the flight scenarios')
    parser.add_argument('--skip-build', action='store_true',
                        help='use the existing firmware and physics sidecar')
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--timeout', type=common.positive_float, default=600,
                        help='per-scenario timeout in seconds')
    args = parser.parse_args()
    unknown = sorted(set(args.scenario) - set(SCENARIOS))
    if unknown:
        parser.error('unknown scenario: %s' % ', '.join(unknown))
    scenarios = args.scenario or SCENARIOS
    if not args.skip_build:
        flight.build_physics(root)
        flight.build_quadplane(root)
    needed = [args.firmware]
    if any(name in FLIGHT_SCENARIOS for name in scenarios):
        needed.append(args.physics)
    for path in needed:
        if not path.is_file():
            parser.error('does not exist: %s' % path)
    default_renode = root / 'build' / 'renode' / 'renode'
    if args.renode is None and default_renode.is_file():
        args.renode = str(default_renode)
    output_dir = (args.output_dir or root / 'build' / 'renode-test' /
                  ('sdcard-fault-' + time.strftime('%Y%m%d-%H%M%S'))).resolve()
    if output_dir.exists():
        parser.error('--output-dir already exists: %s' % output_dir)
    output_dir.mkdir(parents=True)
    failed = []
    reference = None
    for name in scenarios:
        try:
            if name in FLIGHT_SCENARIOS:
                run_flight_scenario(args, root, name, output_dir)
                continue
            if name in CRASHDUMP_SCENARIOS:
                run_crashdump_scenario(args, root, name, output_dir)
                continue
            if name == GROUND_FAULT_SCENARIO:
                run_ground_fault_scenario(args, root, name, output_dir)
                continue
            if reference is None:
                texts, unhealthy, ready_ms, _, _ = run_boot(
                    args, root, 'boot-working-card', output_dir, None)
                reference = (texts, unhealthy, ready_ms)
                print('boot-working-card: reported %s, unhealthy 0x%x' % (
                    sorted(texts), unhealthy), flush=True)
            run_boot_scenario(args, root, name, output_dir, reference)
        except (OSError, RuntimeError) as error:
            print('FAILED %s: %s' % (name, error), file=sys.stderr, flush=True)
            failed.append(name)
    print('artifacts in %s' % output_dir, flush=True)
    if failed:
        print('SD card fault failed: %s' % ', '.join(failed), file=sys.stderr)
        return 1
    print('SD card fault passed', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
