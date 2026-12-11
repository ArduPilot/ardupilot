#!/usr/bin/env python3

# AP_FLAKE8_CLEAN

"""Boot CubeOrangePlus Copter with a microSD card that cannot serve reads.

The emulated card identifies but never returns a data block, like a card
whose flash has failed. The firmware must give up on the card and keep
running instead of waiting for it forever.

boot          the vehicle reaches a heartbeat and keeps running
iomcu-update  with the real IOMCU and its application erased, the FMU
              uploads the IOMCU firmware and the IOMCU runs it
"""

import argparse
import re
import subprocess
import sys
import time

from pathlib import Path

from pymavlink import mavutil

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import test_mission as common  # noqa: E402

from launch import MONITOR_COMMAND_ERROR_RE  # noqa: E402
from launch import MonitorClient  # noqa: E402

SCENARIOS = {
    'boot': [],
    'iomcu-update': ['--real-iomcu', '--iomcu-force-update'],
}
# vehicle time to keep watching after the first heartbeat
RUN_SECONDS = 60
IOMCU_APP_START = 0x08001000
FAILURE_TEXTS = (
    'Failed to update IO firmware',
    'IOMCU is unhealthy',
    # the main loop blocked on a lock held by the thread retrying the card
    'CRITICAL Deadlock',
    'Internal Errors',
)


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


def watch_vehicle(connection, renode, log_path, deadline):
    '''Collect STATUSTEXT for RUN_SECONDS of vehicle time after boot.'''
    texts = []
    boot_ms = None
    while time.monotonic() < deadline:
        message = common.recv_match(
            connection, renode, log_path, ['STATUSTEXT', 'SYSTEM_TIME'],
            deadline)
        if message.get_type() == 'STATUSTEXT':
            print('vehicle: %s' % message.text, flush=True)
            texts.append(message.text)
            continue
        if boot_ms is None:
            boot_ms = message.time_boot_ms
        elif message.time_boot_ms - boot_ms >= RUN_SECONDS * 1000:
            return texts
    raise RuntimeError('vehicle stopped running within %u s of boot; last '
                       'messages: %s' % (RUN_SECONDS, texts[-3:]))


def run_scenario(args, root, name, output_dir):
    state_dir = output_dir / name
    state_dir.mkdir(parents=True)
    log_path = output_dir / ('%s-renode.log' % name)
    uart_port = common.unused_tcp_port()
    monitor_port = common.unused_tcp_port()
    command = [
        sys.executable, str(root / 'Tools' / 'renode' / 'run.py'),
        'CubeOrangePlus',
        '--vehicle', 'arducopter',
        '--firmware', str(args.firmware),
        '--state-dir', str(state_dir),
        '--uart-port', str(uart_port),
        '--port', str(monitor_port),
        '--sdcard-read-fault',
        '--unthrottled',
    ] + SCENARIOS[name]
    if args.renode:
        command += ['--renode', args.renode]
    deadline = time.monotonic() + args.timeout
    with log_path.open('w') as log:
        renode = subprocess.Popen(
            command, cwd=root, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
    connection = None
    client = MonitorClient('127.0.0.1', monitor_port)
    try:
        connection = common.connect_mavlink(uart_port, renode, log_path, deadline)
        connection.setup_logfile(str(output_dir / ('%s.tlog' % name)))
        connection.mav.request_data_stream_send(
            connection.target_system, connection.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
        print('%s: heartbeat' % name, flush=True)
        texts = watch_vehicle(connection, renode, log_path, deadline)
        failures = [text for text in texts
                    if any(failure in text for failure in FAILURE_TEXTS)]
        if failures:
            raise RuntimeError('%s: %s' % (name, failures[0]))

        connect_monitor(client, renode, log_path, deadline)
        triggered = monitor(client, 'sysbus.sdmmc ReadFaultTriggered')
        if 'True' not in triggered:
            raise RuntimeError('%s: the firmware never read the card' % name)
        print('%s: card reads failed, vehicle kept running' % name, flush=True)

        if name == 'iomcu-update':
            monitor(client, 'mach set "iomcu"')
            response = monitor(client, 'sysbus.cpu PC')
            match = re.search(r'0x([0-9A-Fa-f]+)', response)
            if match is None:
                raise RuntimeError('IOMCU PC not readable: %s' % response)
            pc = int(match.group(1), 16)
            if pc < IOMCU_APP_START:
                raise RuntimeError('IOMCU still in its bootloader, PC 0x%08X' % pc)
            print('iomcu-update: IOMCU runs the uploaded firmware', flush=True)
    finally:
        client.close()
        if connection is not None:
            connection.close()
        common.stop_process_group(renode)


def main():
    root = Path(__file__).resolve().parents[3]
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('scenario', nargs='*',
                        help='scenarios to run: %s (default: all)' %
                        ', '.join(sorted(SCENARIOS)))
    parser.add_argument('--renode', help='Renode executable')
    parser.add_argument(
        '--firmware', type=Path,
        default=root / 'build' / 'CubeOrangePlus' / 'bin' / 'arducopter',
        help='CubeOrangePlus ArduCopter ELF')
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--timeout', type=common.positive_float, default=600)
    args = parser.parse_args()
    unknown = sorted(set(args.scenario) - set(SCENARIOS))
    if unknown:
        parser.error('unknown scenario: %s' % ', '.join(unknown))
    if not args.firmware.is_file():
        parser.error('firmware does not exist: %s' % args.firmware)
    output_dir = (args.output_dir or root / 'build' / 'renode-test' /
                  ('sdcard-fault-' + time.strftime('%Y%m%d-%H%M%S'))).resolve()
    if output_dir.exists():
        parser.error('--output-dir already exists: %s' % output_dir)
    output_dir.mkdir(parents=True)
    for name in args.scenario or sorted(SCENARIOS):
        run_scenario(args, root, name, output_dir)
    print('SD card fault passed; artifacts in %s' % output_dir, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
