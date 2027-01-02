#!/usr/bin/env python3
"""Validate real DISTANCE_SENSOR packets from the Linux VL53L7CX example."""
import argparse
import os
import subprocess
import tempfile
import time

from pathlib import Path

from pymavlink import mavutil


def check_link(rx):
    heartbeat = rx.wait_heartbeat(timeout=5)
    if not heartbeat or heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        raise SystemExit('FAIL: missing or armed bench heartbeat')
    system, component = heartbeat.get_srcSystem(), heartbeat.get_srcComponent()
    rx.mav.param_request_list_send(system, component)
    param = rx.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
    if not param or param.param_id != 'PRX1_TYPE' or param.param_value != 19:
        raise SystemExit(f'FAIL: expected PRX1_TYPE=19, got {param}')
    if not rx.recv_match(type='DISTANCE_SENSOR', blocking=True, timeout=9):
        raise SystemExit('FAIL: no initial distance stream before disable')
    for interval in (-1, 0):
        cmd = mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL
        rx.mav.command_long_send(system, component, cmd, 0, 132, interval, 0, 0, 0, 0, 0)
        ack = rx.recv_match(type='COMMAND_ACK', blocking=True, timeout=2)
        if not ack or ack.command != cmd or ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise SystemExit(f'FAIL: interval {interval} not acknowledged: {ack}')
        if interval == -1 and rx.recv_match(type='DISTANCE_SENSOR', blocking=True, timeout=0.4):
            raise SystemExit('FAIL: distance stream did not stop')
    print('PASS: disarmed heartbeat, PRX1_TYPE, interval disable and restore')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=14677)
    args = parser.parse_args()
    binary = Path(__file__).resolve().parents[4] / 'build/linux/examples/VL53L7CX'
    endpoint = f'127.0.0.1:{args.port}'
    rx = mavutil.mavlink_connection('udpin:' + endpoint)
    samples = {}
    frames = set()
    with tempfile.TemporaryDirectory() as work:
        proc = subprocess.Popen([str(binary), '--serial0', 'udp:' + endpoint], cwd=work,
                                env=dict(os.environ, VL53L7CX_MAVLINK='1'))
        try:
            check_link(rx)
            deadline = time.monotonic() + 14
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    raise SystemExit(f'FAIL: example exited with {proc.returncode}')
                msg = rx.recv_match(type=['DISTANCE_SENSOR', 'NAMED_VALUE_INT'], blocking=True, timeout=0.5)
                if msg is None:
                    continue
                if msg.get_type() == 'NAMED_VALUE_INT':
                    if msg.name == 'PRX_FRAME' and 0 <= msg.time_boot_ms - msg.value <= 500:
                        frames.add(msg.value)
                    continue
                if not (msg.type == mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER and
                        msg.orientation in (0, 1, 7) and msg.id == 10 + msg.orientation and
                        msg.min_distance == 2 and msg.max_distance == 350):
                    raise SystemExit(f'FAIL: unexpected packet: {msg}')
                if msg.current_distance == msg.max_distance:
                    continue  # ArduPilot also sends the range limit for an expired sector
                if not msg.min_distance <= msg.current_distance < msg.max_distance:
                    raise SystemExit(f'FAIL: out-of-range distance: {msg}')
                if msg.id not in samples:
                    print(msg, flush=True)
                samples.setdefault(msg.id, {})[msg.time_boot_ms] = msg.current_distance
                if len(samples.get(10, {})) >= 15 and len(frames) >= 10:
                    break
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            rx.close()
    for sensor_id, readings in sorted(samples.items()):
        print(f'ID {sensor_id}: {len(readings)} samples, {min(readings.values())}..{max(readings.values())} cm')
    front = samples.get(10, {})
    if len(frames) < 10:
        raise SystemExit(f'FAIL: only {len(frames)} distinct fresh sensor frames')
    print(f'PASS: {len(frames)} distinct fresh sensor frames')
    if len(front) < 10 or max(front) - min(front) < 800:
        raise SystemExit('FAIL: insufficient front returns; check I2C and place a target ahead')
    print('PASS: MAVLink DISTANCE_SENSOR (132), front sector, distinct timestamps and valid ranges')


if __name__ == '__main__':
    main()
