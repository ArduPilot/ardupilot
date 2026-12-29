#!/usr/bin/env python3
"""Audit MISSION_ITEM_INT storage on a disarmed SITL instance, including a cold restart."""
# AP_FLAKE8_CLEAN

import argparse
import csv
import math
import re
import struct
import tempfile
import time
import xml.etree.ElementTree as ET

from collections import Counter
from functools import partial
from pathlib import Path

from mission_storage_compat import boot
from mission_storage_compat import receive
from pymavlink import mavutil

M = mavutil.mavlink
ROOT = Path(__file__).resolve().parents[2]
LOCATION = (-353629381, 1491650857, 100.25)
HOME = (16, 3, 0, 0, 0, 0, *LOCATION)
FIELDS = ('command', 'frame', 'param1', 'param2', 'param3', 'param4', 'x', 'y', 'z')
# Keyed by MAV_CMD number. p5/p6 are integers on the MISSION_ITEM_INT wire.
# Values chosen to expose narrowing without executing any mission.
VECTORS = {
    16: (1.75, 301.25, -37.5, 123.25), 17: (0, 0, -51.25, 123.5), 18: (1.75, 0, -375.5, 1),
    19: (3.75, 0, -55.25, 1), 20: (), 21: (12.75, 1, 0, 123.5), 22: (12.5, 0, 1, 123.25),
    30: (2,), 31: (1, -33.75, 0, 1), 36: (-90.25,), 82: (0.75,), 92: (1,), 93: (1.75, 12, 15, 30),
    4501: (0, 1), 112: (0.75,), 114: (15.75,), 115: (33.25, 12.75, -1, 1), 177: (1, -1),
    601: (37, 3), 600: (37,), 178: (1, 12.75, 55.25), 179: (1,), 181: (1, 1), 182: (1, 3, 0.75),
    183: (9, 1450), 184: (9, 1450, 3, 0.75), 188: (), 189: (), 191: (32.75,), 195: (1,), 197: (1,),
    201: (3, 5, 7), 202: (1, 250, 8, 400, 2, 4, 0.75), 203: (1, 25, -1, 1, 1, 3, 4),
    205: (-15.25, 3.5, 25.75, 15, 7, 8, 4), 206: (12.75, 25, 1, 2), 207: (1, 3), 218: (7, 2),
    208: (1,), 210: (1,), 211: (1, 1), 222: (0.75, 2.25, 100.5, 30.25), 212: (1, 3),
    83: (123.25, 2.75, 0.75), 84: (0, 1, 0, 123.5), 85: (1, 0, 15.25, 123.5), 3000: (4, 1),
    194: (1,), 223: (1, 1, 12.375, 1), 94: (12.375,), 213: (-15.25, 2.75, 1),
    42600: (1, 1, -3.25, 0.75), 215: (3.75,), 216: (1,), 217: (3, -1.75, 4.25, 7.125),
    42702: (4, 0.75, 12345.25, -17.03125, 12, -2), 42703: (3.75, -12.25, 5.5, 90.25, 2),
    193: (1,), 1000: (-30.25, 120.5, 2.75, -3.5, 16, 0, 1), 2000: (1, 0.75, 3, 1001),
    2001: (1,), 531: (2, 35.75, 1), 532: (2, 35.75, 1), 534: (1, 2, 3), 2500: (1, 2.75, 3),
    2501: (1, 2), 196: (1, 0, 0, 0, -15, 20, 23.375),
}
EXTRA = {
    16: [(0, 0, 0, math.nan), (0, 255, 255, 0), (0, 0, 0, -0.0), (0, 0, 0, 0, *LOCATION[:2], -1.125),
         (1.75, 301.25, -37.5, 123.25, *LOCATION[:2], -1.125)],
    4501: [(0, 1, 0, 0, *LOCATION[:2], 0.005)],
    205: [(1, 2, 3, 4.25, -353629381, 1491650857, 4)],
    206: [(3.25, -1, 1, math.nan)],
    17: [(0, 0, 50, math.nan)], 18: [(0.5, 0, -100), (2, 0, 1000)],
    19: [(3, 0, -1)], 21: [(0, 0, 0, math.nan), (0, 0, 0, -45.5)],
    22: [(0, 0, 0, math.nan)], 36: [(90, math.nan, math.nan, math.nan)],
    83: [(100, 2, 255), (100, 2, 3.25)], 84: [(0, 0, 0, math.nan)], 85: [(0, 0, math.nan, math.nan)],
    93: [(-1, 23, 59, 59)], 178: [(0, -1, -1)], 195: [(math.nan,)], 197: [(math.nan,)],
    94: [(2.5,), (0.005,)], 196: [(1, 0, 0, 0, 1, -2, -34.375), (0, 0, 0, 0, 1, -2, 12.5)],
    215: [(65535,), (0.25,)], 222: [(10, 1, 100, 50), (2.25,), (0.0005,)], 223: [(1, 0, 2.5), (1, 0, 0.005)],
    1000: [(math.nan, math.nan, 2.25, -3.5), (math.nan, math.nan, math.nan, math.nan, 2)],
    42702: [(1, 1, 1.5, -2.5, 32767, -32768)], 42703: [(1, -180, 90, 360, 2)],
    531: [(2, 20, math.nan)], 532: [(2, 20, math.nan)], 2500: [(1, 1, math.nan)], 2501: [(1, math.nan)],
}


def inventory():
    source = (ROOT / 'libraries/AP_Mission/AP_Mission.cpp').read_text()
    switch = source.split('// command specific conversions from mavlink packet to mission command')[1]
    names = set(re.findall(r'case (MAV_CMD_\w+):', switch.split('// copy location from mavlink')[0]))
    locations = source.split('bool AP_Mission::stored_in_location(')[1].split('return true;')[0]
    xml = ROOT / 'modules/mavlink/message_definitions/v1.0'
    commands = {}
    for dialect in ('minimal', 'standard', 'common', 'ardupilotmega'):
        for entry in ET.parse(xml / (dialect + '.xml')).findall(".//enum[@name='MAV_CMD']/entry"):
            name = entry.get('name')
            if name in names:
                commands[int(entry.get('value'))] = (name, 'case ' + name + ':' in locations)
    if set(commands) != set(VECTORS) or {n for n, _ in commands.values()} != names:
        raise ValueError("Update test vectors for changed parser/XML: %s %s" % (
            names - {n for n, _ in commands.values()}, set(commands) ^ set(VECTORS)))
    return commands


def float32(value):
    return struct.unpack('<f', struct.pack('<f', value))[0]


def cases():
    for cmd, (name, location) in sorted(inventory().items()):
        for i, params in enumerate([(), VECTORS[cmd]] + EXTRA.get(cmd, [])):
            values = [0] * 4 + (list(LOCATION) if location else [0] * 3)
            values[:len(params)] = params
            # A jump to home is rejected by the mission protocol.
            if cmd == 177 and not i:
                values[0] = 1
            for pos in (0, 1, 2, 3, 6):
                values[pos] = float32(values[pos])
            frame = M.MAV_FRAME_GLOBAL_RELATIVE_ALT if location else M.MAV_FRAME_MISSION
            yield name, i, (cmd, frame, *values)


def upload(link, items):
    # entries which an earlier upload left unused count as overhead
    link.mav.mission_clear_all_send(1, 1)
    ack = receive(link, 'MISSION_ACK')
    if ack.type != M.MAV_MISSION_ACCEPTED:
        raise RuntimeError('Clear failed: %s' % ack)
    link.mav.mission_count_send(1, 1, len(items) + 1)
    while True:
        msg = receive(link, ['MISSION_REQUEST', 'MISSION_REQUEST_INT', 'MISSION_ACK'])
        if msg.get_type() == 'MISSION_ACK':
            return msg.type
        cmd, frame, *values = items[msg.seq - 1] if msg.seq else HOME
        link.mav.mission_item_int_send(1, 1, msg.seq, frame, cmd, 0, 1, *values)


def read(link, seq):
    link.mav.mission_request_int_send(1, 1, seq)
    msg = receive(link, ['MISSION_ITEM_INT', 'MISSION_ACK'])
    if msg.get_type() != 'MISSION_ITEM_INT' or msg.seq != seq:
        raise RuntimeError('Read failed at %u: %s' % (seq, msg))
    return tuple(getattr(msg, key) for key in FIELDS)


def compare(sent, actual):
    # altitudes are stored to the nearest centimetre
    return ' '.join('%s=%s->%s' % (k, a, b) for k, a, b in zip(FIELDS, sent, actual)
                    if a != b and not (math.isnan(a) and math.isnan(b)) and not (k == 'z' and abs(a - b) < 0.00501))


def test(binary, directory, model, instance):
    launch = partial(boot, binary, directory, instance=instance, model=model)
    with launch() as link:
        link.mav.param_set_send(1, 1, b'BRD_SD_MISSION', 32, M.MAV_PARAM_TYPE_REAL32)
        msg = receive(link, 'PARAM_VALUE')
        if msg.param_id != 'BRD_SD_MISSION' or msg.param_value != 32:
            raise RuntimeError(msg)
    accepted = []
    rows = []
    with launch() as link:
        if model == "vectored":
            time.sleep(3)
        for name, i, item in cases():
            ack = upload(link, [item])
            row = dict(name=name, variant=i, sent=' '.join(map(str, item)), ack=ack,
                       frame_out='', changes='', extra='', base='')
            rows.append(row)
            if ack != M.MAV_MISSION_ACCEPTED:
                continue
            actual = read(link, 1)
            link.mav.mission_ack_send(1, 1, 0)
            row['frame_out'] = actual[1]
            row['changes'] = compare(item, (actual[0], item[1], *actual[2:]))
            if item[1] == M.MAV_FRAME_GLOBAL_RELATIVE_ALT and actual[1] != item[1]:
                raise RuntimeError('Location frame changed for %s' % name)
            # the SD file is written back some time after the acknowledgement
            time.sleep(1.5)
            data = (Path(directory) / 'mission.stg').read_bytes()
            if len(data) != 32768:
                raise RuntimeError('Expected 32 KiB SD file')
            row['base'] = data[19:34].hex()
            magic, blocks = struct.unpack_from('<4sH', data, len(data) - 8)
            if magic == b'MTB1' and blocks not in (1, 2, 3):
                raise RuntimeError('Invalid extension table')
            row['extra'] = blocks * 12 if magic == b'MTB1' else 0
            accepted.append((item, actual, row['extra']))
        ack = upload(link, [item for item, _, _ in accepted])
        if ack != M.MAV_MISSION_ACCEPTED:
            raise RuntimeError('Mixed upload failed: %s' % ack)
    data = (Path(directory) / 'mission.stg').read_bytes()
    magic, blocks = struct.unpack_from('<4sH', data, len(data) - 8)
    if magic != b'MTB1' or blocks * 12 != sum(a[2] for a in accepted):
        raise RuntimeError('Mixed extension overhead differs from single-item uploads')
    with launch() as link:
        # Sub emits a standby heartbeat while still initialising sensors.
        if model == 'vectored':
            time.sleep(3)
        link.mav.mission_request_list_send(1, 1)
        if receive(link, 'MISSION_COUNT').count != len(accepted) + 1:
            raise RuntimeError('Mission length changed on reboot')
        for seq, (_, expected, _) in enumerate(accepted, 1):
            delta = compare(expected, read(link, seq))
            if delta:
                raise RuntimeError('Item %u changed on reboot: %s' % (seq, delta))
        link.mav.mission_ack_send(1, 1, 0)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--model', default='plane')
    parser.add_argument('--instance', type=int, default=82)
    parser.add_argument('--expect', type=Path, help='Compare against a reviewed CSV for this vehicle')
    args = parser.parse_args()
    if args.expect and args.output.resolve() == args.expect.resolve():
        parser.error('Choose an output path different from the reference')
    with tempfile.TemporaryDirectory() as directory:
        rows = test(args.binary.resolve(), directory, args.model, args.instance)
    with args.output.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    print('ACKs', Counter(row['ack'] for row in rows), 'changed', sum(bool(row['changes']) for row in rows))
    if any(row['changes'] for row in rows):
        raise RuntimeError('Accepted command changed on download, see %s' % args.output)
    if args.expect and args.expect.read_text() != args.output.read_text():
        raise RuntimeError('Results differ from reference CSV')


if __name__ == '__main__':
    main()
