#!/usr/bin/env python3

# AP_FLAKE8_CLEAN

"""Run CubeOrangePlus QuadPlane with a failing microSD card.

The card fails in one of two ways, emulated by AP_STM32H7_SDMMC: reads
never return data (read) or writes are never taken (write). The firmware
must give up on the card and keep running instead of waiting for it
forever.

boot-read            the card fails from power-up; the vehicle must finish
boot-write           booting and keep running
"""

import argparse
import subprocess
import sys
import time

from pathlib import Path

from pymavlink import mavutil

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import test_mission as common  # noqa: E402
import test_physics_flight as flight  # noqa: E402

from launch import MONITOR_COMMAND_ERROR_RE  # noqa: E402
from launch import MonitorClient  # noqa: E402

# boot scenario: run.py --sdcard-fault value
BOOT_SCENARIOS = {
    'boot-read': 'read',
    'boot-write': 'write',
}
SCENARIOS = list(BOOT_SCENARIOS)
# vehicle time to keep watching after boot completes; prearm failures are
# reported every 30 s
RUN_AFTER_READY_MS = 65000
FAILURE_TEXTS = (
    # the main loop blocked on a lock held by the thread retrying the card
    'CRITICAL Deadlock',
    'Internal Errors',
)
# longest gap between ATTITUDE messages, which the main loop sends; a main
# loop blocked on the card shows up as a gap
# on the ground the main loop may use the card itself, which can take
# seconds while the card fails
MAX_GROUND_GAP_MS = 10000
ATTITUDE_RATE_HZ = 10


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


def run_boot_scenario(args, root, name, output_dir):
    '''Boot with the card failing from power-up. The vehicle must finish
    booting and keep running without a reboot or a long main loop stall.'''
    state_dir = output_dir / name
    state_dir.mkdir(parents=True)
    log_path = output_dir / ('%s-renode.log' % name)
    deadline = time.monotonic() + args.timeout
    renode, uart_port, monitor_port = start_boot(
        args, root, state_dir, log_path, BOOT_SCENARIOS[name])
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
        watch = MainLoopWatch(name, MAX_GROUND_GAP_MS)
        ready = False
        ready_ms = None
        while ready_ms is None or watch.last_boot_ms < ready_ms + RUN_AFTER_READY_MS:
            message = common.recv_match(
                connection, renode, log_path,
                ['STATUSTEXT', 'ATTITUDE', 'SYSTEM_TIME'], deadline)
            if message.get_type() == 'STATUSTEXT' and 'ArduPilot Ready' in message.text:
                if ready:
                    raise RuntimeError('%s: vehicle rebooted after boot completed' % name)
                ready = True
                # setup may delay telemetry; watch the main loop from here
                watch.last_attitude_ms = None
            watch.update(message)
            if ready and ready_ms is None and hasattr(message, 'time_boot_ms'):
                # the text has no timestamp, and may be the first message sent
                ready_ms = message.time_boot_ms
                print('%s: boot completed at %u ms' % (name, ready_ms), flush=True)
        connect_monitor(client, renode, log_path, deadline)
        check_fault_triggered(client, name)
        print('%s: passed, boot %u ms, longest main loop gap %u ms' % (
            name, ready_ms, watch.max_attitude_gap_ms), flush=True)
    finally:
        client.close()
        if connection is not None:
            connection.close()
        common.stop_process_group(renode)


class MainLoopWatch:
    '''Checks that the main loop keeps running and the vehicle never reboots.'''

    def __init__(self, name, max_gap_ms):
        self.name = name
        self.last_attitude_ms = None
        self.max_attitude_gap_ms = 0
        self.max_gap_ms = max_gap_ms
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
    parser.add_argument('--skip-build', action='store_true',
                        help='use the existing firmware')
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--timeout', type=common.positive_float, default=600,
                        help='per-scenario timeout in seconds')
    args = parser.parse_args()
    unknown = sorted(set(args.scenario) - set(SCENARIOS))
    if unknown:
        parser.error('unknown scenario: %s' % ', '.join(unknown))
    scenarios = args.scenario or SCENARIOS
    if not args.skip_build:
        flight.build_quadplane(root)
    if not args.firmware.is_file():
        parser.error('does not exist: %s' % args.firmware)
    default_renode = root / 'build' / 'renode' / 'renode'
    if args.renode is None and default_renode.is_file():
        args.renode = str(default_renode)
    output_dir = (args.output_dir or root / 'build' / 'renode-test' /
                  ('sdcard-fault-' + time.strftime('%Y%m%d-%H%M%S'))).resolve()
    if output_dir.exists():
        parser.error('--output-dir already exists: %s' % output_dir)
    output_dir.mkdir(parents=True)
    failed = []
    for name in scenarios:
        try:
            run_boot_scenario(args, root, name, output_dir)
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
