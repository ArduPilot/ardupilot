#!/usr/bin/env python3
"""Check precision and incompatible mission publication against unmodified Plane SITL."""
# AP_FLAKE8_CLEAN

import argparse
import functools
import math
import tempfile
import time

from pathlib import Path

from mission_storage_compat import boot as start_sitl
from mission_storage_compat import receive
from pymavlink import mavutil

M = mavutil.mavlink
LOC = (-353629380, 1491650850, 100)
HOME = (16, 0, 0, 0, 0, *LOC)
GATE = (4501, 0, 1, 0, 0, *LOC)
PRECISE = [
    HOME, HOME,
    (16, 0, 0, 0, 0, *LOC[:2], -1.125),
    (16, 1.75, 5.25, 7.75, 90.125, *LOC[:2], -1.125),
    (42702, 4, 0.75, 12345.25, -17.03125, 12, -2, 0),
    (42703, 3.75, -12.25, 5.5, 90.25, 2, 0, 0),
    (1000, -30.25, 120.5, 0, 0, 16, 0, 1),
    (1000, math.nan, math.nan, 2.25, -3.5, 0, 0, 1),
    (17, 0, 0, -50.25, 0, *LOC),
    (31, 0, -37.5, 0, 0, *LOC),
    (22, 12.25, 0, 0, 0, *LOC),
    (21, 14.75, 0, 0, 1, *LOC),
    (36, -95.75, 0, 0, 0, *LOC),
    (222, 0.75, 1, 100, 50, 0, 0, 0),
    (215, 3.75, 0, 0, 0, 0, 0, 0),
    (83, 100, 2, 0.75, 0, 0, 0, 0),
    (94, 12.375, 0, 0, 0, *LOC),
    (223, 1, 0, 12.375, 0, 0, 0, 0),
    (196, 1, 0, 0, 0, -15, 20, -34.375),
]
LEGACY = [
    HOME, HOME,
    (16, 0, 0, 0, 0, *LOC[:2], -1.1200000047683716),
    (16, 0, 5, 7, 0, *LOC[:2], -1.1200000047683716),
    (42702, 4, 1, 12344, -17.03125, 12, -2, 0),
    (42703, 3, -12, 5, 90, 2, 0, 0),
    (1000, -30, 120, 0, 0, 16, 0, 1),
    (1000, 127, 0, 2, -3, 0, 0, 1),
    (17, 0, 0, -50, 0, *LOC),
    (31, 0, -37, 0, 0, *LOC),
    (22, 12, 0, 0, 0, *LOC),
    (21, 14, 0, 0, 1, *LOC),
    (36, -95, 0, 0, 0, *LOC),
    (222, 1, 1, 100, 50, 0, 0, 0),
    (215, 3, 0, 0, 0, 0, 0, 0),
    (83, 100, 2, 1, 0, 0, 0, 0),
    (94, 12.369999885559082, 0, 0, 0, *LOC),
    (223, 1, 0, 12.369999885559082, 0, 0, 0, 0),
    (196, 1, 0, 0, 0, -15, 20, -34.369998931884766),
]


def upload(link, items, cut=False, expected=M.MAV_MISSION_ACCEPTED):
    link.mav.mission_count_send(1, 1, len(items))
    while True:
        msg = receive(link, ["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"])
        if msg.get_type() == "MISSION_ACK":
            if msg.type != expected or cut:
                raise RuntimeError(msg)
            return
        cmd, *fields = items[msg.seq]
        has_location = cmd in (16, 17, 21, 22, 31, 36, 94, 4501)
        frame = M.MAV_FRAME_GLOBAL_RELATIVE_ALT if has_location else M.MAV_FRAME_MISSION
        link.mav.mission_item_int_send(1, 1, msg.seq, frame, cmd, 0, 1, *fields)
        if cut and msg.seq == len(items) - 1:
            return


def check(link, items):
    # a recovery after a cut install finishes on the IO thread after boot
    for _ in range(40):
        link.mav.mission_request_list_send(1, 1)
        count = receive(link, "MISSION_COUNT").count
        if count == len(items) or (not items and count == 1):
            break
        time.sleep(0.5)
    if count != len(items) and not (not items and count == 1):
        raise RuntimeError("Expected %u items, got %u" % (len(items), count))
    for seq in range(1, count):
        link.mav.mission_request_int_send(1, 1, seq)
        m = receive(link, "MISSION_ITEM_INT")
        actual = (m.command, m.param1, m.param2, m.param3, m.param4, m.x, m.y, m.z)
        if m.seq != seq or not all(a == b or (math.isnan(a) and math.isnan(b)) for a, b in zip(actual, items[seq])):
            raise RuntimeError("Expected %s, got %s" % (items[seq], m))
    link.mav.mission_ack_send(1, 1, 0)
    print("Verified %u records" % count, flush=True)


def exercise(old, new, sd_kb, instance):
    boot = functools.partial(start_sitl, instance=instance)
    with tempfile.TemporaryDirectory() as directory:
        if sd_kb:
            with boot(old, directory) as link:
                link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, M.MAV_PARAM_TYPE_REAL32)
                ack = receive(link, "PARAM_VALUE")
                if ack.param_id != "BRD_SD_MISSION" or ack.param_value != sd_kb:
                    raise RuntimeError(ack)
        with boot(new, directory) as link:
            upload(link, PRECISE)
            check(link, PRECISE)
        with boot(old, directory) as link:
            check(link, LEGACY)
        with boot(new, directory) as link:
            check(link, PRECISE)
        edited = LEGACY.copy()
        edited[1] = (16, 0, 0, 0, 0, LOC[0] + 1, *LOC[1:])
        with boot(old, directory) as link:
            upload(link, edited)
        # Only the edited item loses its precision.
        kept = [PRECISE[0], edited[1], *PRECISE[2:]]
        with boot(new, directory) as link:
            check(link, kept)
            upload(link, [HOME, (4501, 1, 0, 0, 0, *LOC)], expected=M.MAV_MISSION_INVALID_PARAM1)
            upload(link, [HOME, (4501, 0, 0.5, 0, 0, *LOC)], expected=M.MAV_MISSION_INVALID_PARAM2)
            check(link, kept)
        gated = [*PRECISE, GATE]
        # The internal barrier follows the compatibility-byte change,
        # before clearing the pending marker. A small SD file also persists
        # MIS_TOTAL first. A staged install has one barrier, MIS_TOTAL,
        # with the pending marker still set.
        barrier = 1 if sd_kb > 64 else 2 if sd_kb else 7
        with boot(new, directory, cut_after=barrier) as link:
            upload(link, gated, cut=True)
        with boot(new, directory) as link:
            check(link, gated)
        with boot(new, directory, cut_after=barrier) as link:
            upload(link, PRECISE, cut=True)
        with boot(new, directory) as link:
            check(link, PRECISE)
        with boot(old, directory) as link:
            check(link, LEGACY)
        with boot(new, directory) as link:
            upload(link, gated)
        with boot(old, directory) as link:
            check(link, [])
        with boot(new, directory) as link:
            check(link, [])
        if not sd_kb:
            # No extension table fits alongside all 655 legacy records.
            full = [HOME] + [LEGACY[1 + i % (len(LEGACY) - 1)] for i in range(654)]
            with boot(new, directory) as link:
                upload(link, full)
                check(link, full)
            with boot(old, directory) as link:
                check(link, full)
    print("Precision, per-item invalidation and gate downgrade checks passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old", type=Path)
    parser.add_argument("new", type=Path)
    parser.add_argument("--storage", type=int, choices=(0, 64, 80), default=0)
    parser.add_argument("--instance", type=int, default=78)
    args = parser.parse_args()
    exercise(args.old.resolve(), args.new.resolve(), args.storage, args.instance)
