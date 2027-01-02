#!/usr/bin/env python3
"""Check mission precision and downgrade compatibility against unmodified Plane SITL."""
# AP_FLAKE8_CLEAN

import argparse
import functools
import math
import os
import struct
import tempfile
import time

from pathlib import Path

from mission_storage_compat import boot as start_sitl
from mission_storage_compat import receive
from pymavlink import mavftp
from pymavlink import mavutil

M = mavutil.mavlink
LOC = (-353629380, 1491650850, 100)
HOME = (16, 0, 0, 0, 0, *LOC)
PRECISE = [
    HOME, HOME,
    (16, 0, 0, 0, 0, *LOC[:2], -1.1200000047683716),
    (16, 1.75, 5.25, 7.75, 90.125, *LOC[:2], -1.1200000047683716),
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
    (42702, 4, 0, 12344, -17.03125, 12, -2, 0),
    (42703, 3, -12, 5, 90, 2, 0, 0),
    (1000, -30, 120, 0, 0, 16, 0, 1),
    (1000, 127, 0, 2, -3, 0, 0, 1),
    (17, 0, 0, -50, 0, *LOC),
    (31, 0, -37, 0, 0, *LOC),
    (22, 12, 0, 0, 0, *LOC),
    (21, 14, 0, 0, 1, *LOC),
    (36, -95, 0, 0, 0, *LOC),
    (222, 0, 1, 100, 50, 0, 0, 0),
    (215, 3, 0, 0, 0, 0, 0, 0),
    (83, 100, 2, 0, 0, 0, 0, 0),
    (94, 12.369999885559082, 0, 0, 0, *LOC),
    (223, 1, 0, 12.369999885559082, 0, 0, 0, 0),
    (196, 1, 0, 0, 0, -15, 20, -34.369998931884766),
]
# MAV_CMD_CONDITION_GATE has a 16-bit id and a location. Param 2 selects 3D.
WIDE = (4501, 0, 0, 0, 0, *LOC)
WIDE_3D = (4501, 0, 1, 0, 0, *LOC)
PLAIN = [HOME, (16, 0, 0, 0, 0, *LOC), (22, 12, 0, 0, 0, *LOC)]
LEGACY_VERSION = 0x65AE
WIDE_VERSION = 0x010065AE


def upload(link, items, expected=M.MAV_MISSION_ACCEPTED):
    link.mav.mission_count_send(1, 1, len(items))
    while True:
        msg = receive(link, ["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"])
        if msg.get_type() == "MISSION_ACK":
            if msg.type != expected:
                raise RuntimeError(msg)
            return
        cmd, *fields = items[msg.seq]
        has_location = cmd in (16, 17, 21, 22, 31, 36, 94, 4501)
        frame = M.MAV_FRAME_GLOBAL_RELATIVE_ALT if has_location else M.MAV_FRAME_MISSION
        link.mav.mission_item_int_send(1, 1, msg.seq, frame, cmd, 0, 1, *fields)


def check(link, items):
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


def version_word(directory):
    # the SD file is written back some time after the acknowledgement
    time.sleep(3)
    return struct.unpack("<I", (Path(directory) / "mission.stg").read_bytes()[:4])[0]


def wide(old, new, sd_kb, instance):
    boot = functools.partial(start_sitl, instance=instance)
    mission = [HOME, PLAIN[1], WIDE, PLAIN[2], WIDE_3D]
    with tempfile.TemporaryDirectory() as directory:
        if sd_kb:
            with boot(old, directory) as link:
                link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, M.MAV_PARAM_TYPE_REAL32)
                receive(link, "PARAM_VALUE")
        with boot(new, directory) as link:
            upload(link, mission)
            check(link, mission)
            if sd_kb and version_word(directory) != WIDE_VERSION:
                raise RuntimeError("Version word not marked")
        with boot(new, directory) as link:
            check(link, mission)
        # Legacy firmware must clear the mission, not skip the unknown items.
        with boot(old, directory) as link:
            check(link, [HOME])
        with boot(new, directory) as link:
            check(link, [HOME])
        # The marker stays until a start up finds no such command left.
        with boot(new, directory) as link:
            upload(link, mission)
            upload(link, PLAIN)
            check(link, PLAIN)
            if sd_kb and version_word(directory) != WIDE_VERSION:
                raise RuntimeError("Version word cleared before a restart")
        with boot(new, directory) as link:
            check(link, PLAIN)
            if sd_kb and version_word(directory) != LEGACY_VERSION:
                raise RuntimeError("Version word still marked after a restart")
        with boot(old, directory) as link:
            check(link, PLAIN)
    print("Wide location checks passed")


def unsupported(old, new, sd_kb, instance):
    boot = functools.partial(start_sitl, instance=instance)
    with tempfile.TemporaryDirectory() as directory:
        if sd_kb:
            with boot(old, directory) as link:
                link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, M.MAV_PARAM_TYPE_REAL32)
                receive(link, "PARAM_VALUE")
        with boot(new, directory) as link:
            upload(link, PLAIN)
            upload(link, [HOME, PLAIN[1], WIDE], expected=M.MAV_MISSION_UNSUPPORTED)
            if sd_kb and version_word(directory) != LEGACY_VERSION:
                raise RuntimeError("Version word marked without the command")
    print("Unsupported command checks passed")


def refused(old, new, sd_kb, instance):
    """Firmware which does not execute a command refuses it by every route, and does not fly a stored one.

    old executes MAV_CMD_CONDITION_GATE, new is Plane built with AP_MISSION_CONDITION_GATE_ENABLED=0."""
    boot = functools.partial(start_sitl, instance=instance)
    stored = [HOME, PLAIN[1], WIDE, PLAIN[2], WIDE_3D, PLAIN[1]]
    with tempfile.TemporaryDirectory() as directory:
        with boot(old, directory) as link:
            link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, M.MAV_PARAM_TYPE_REAL32)
            receive(link, "PARAM_VALUE")
        with boot(old, directory) as link:
            upload(link, stored)
        with boot(new, directory) as link:
            link.mav.mission_request_list_send(1, 1)
            if receive(link, "MISSION_COUNT").count > 1:
                raise RuntimeError("A mission with a command which is not executed was loaded")
            if not prearm_text(link, "Mission format unknown"):
                raise RuntimeError("Arming did not report the unknown format")
        # it was left alone
        with boot(old, directory) as link:
            check(link, stored)
        with boot(new, directory) as link:
            upload(link, PLAIN)
            check(link, PLAIN)
            write_item(link, 1, WIDE, expected=M.MAV_MISSION_UNSUPPORTED)
            write_item(link, 1, WIDE, expected=M.MAV_MISSION_UNSUPPORTED, floats=True)
            check(link, PLAIN)
            upload(link, stored, expected=M.MAV_MISSION_UNSUPPORTED)
            upload(link, PLAIN)
            # a file is stored as far as the refused item, like any other file with one
            ftp_upload(link, [HOME, PLAIN[1], WIDE, PLAIN[2]])
            check(link, [HOME, PLAIN[1]])
            upload(link, PLAIN)
            check(link, PLAIN)
    print("Refused command checks passed")


def corrupt_version(directory):
    path = Path(directory) / "mission.stg"
    data = bytearray(path.read_bytes())
    data[:4] = struct.pack("<I", 0x12345678)
    path.write_bytes(data)


def prearm_text(link, wanted):
    link.mav.command_long_send(1, 1, M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    end = time.time() + 10
    while time.time() < end:
        msg = link.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
        if msg is not None and wanted in msg.text:
            return True
    return False


def unknown_version(old, new, sd_kb, instance):
    if not sd_kb:
        raise RuntimeError("Needs the SD file: use --storage 64")
    boot = functools.partial(start_sitl, instance=instance)
    with tempfile.TemporaryDirectory() as directory:
        with boot(old, directory) as link:
            link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, M.MAV_PARAM_TYPE_REAL32)
            receive(link, "PARAM_VALUE")
        for how in ("clear", "upload"):
            print("Unknown version, then %s" % how, flush=True)
            with boot(new, directory) as link:
                upload(link, PLAIN)
                check(link, PLAIN)
            time.sleep(1)
            corrupt_version(directory)
            with boot(new, directory) as link:
                link.mav.mission_request_list_send(1, 1)
                if receive(link, "MISSION_COUNT").count > 1:
                    raise RuntimeError("Unknown format reported items")
                if not prearm_text(link, "Mission format unknown"):
                    raise RuntimeError("Arming did not report the unknown format")
                if how == "clear":
                    link.mav.mission_clear_all_send(1, 1)
                    ack = receive(link, "MISSION_ACK")
                    if ack.type != M.MAV_MISSION_ACCEPTED:
                        raise RuntimeError(ack)
                upload(link, PLAIN)
                check(link, PLAIN)
                if prearm_text(link, "Failed to open"):
                    raise RuntimeError("Arming still reports the failed open after the mission was replaced")
            with boot(new, directory) as link:
                check(link, PLAIN)
            with boot(old, directory) as link:
                check(link, PLAIN)
        print("Unknown version, then clear, with extensions", flush=True)
        with boot(new, directory) as link:
            upload(link, PRECISE)
            check(link, PRECISE)
        time.sleep(1)
        corrupt_version(directory)
        with boot(new, directory) as link:
            link.mav.mission_clear_all_send(1, 1)
            ack = receive(link, "MISSION_ACK")
            if ack.type != M.MAV_MISSION_ACCEPTED:
                raise RuntimeError(ack)
            # the records are the ones the extensions were written for
            upload(link, LEGACY)
            check(link, LEGACY)
        with boot(new, directory) as link:
            check(link, LEGACY)
    print("Unknown version checks passed")


def fetch(link):
    """Download the mission as (command, params, x, y, z) tuples, index 0 included."""
    link.mav.mission_request_list_send(1, 1)
    count = receive(link, "MISSION_COUNT").count
    items = []
    for seq in range(1, count):
        link.mav.mission_request_int_send(1, 1, seq)
        m = receive(link, "MISSION_ITEM_INT")
        items.append((m.command, m.param1, m.param2, m.param3, m.param4, m.x, m.y, m.z))
    link.mav.mission_ack_send(1, 1, 0)
    return [HOME, *items]


def altitudes(old, new, instance):
    """Altitudes are stored to the nearest centimetre and take no extension space."""
    boot = functools.partial(start_sitl, instance=instance)

    def waypoints(z, count):
        return [HOME] + [(16, 0, 0, 0, 0, LOC[0] + i, LOC[1], z) for i in range(count)]

    with tempfile.TemporaryDirectory() as directory:
        # 400 waypoints at 35.1 m go in, come out and go in again
        with boot(new, directory) as link:
            upload(link, waypoints(35.1, 400))
            first = fetch(link)
            upload(link, first)
            if fetch(link) != first:
                raise RuntimeError("Altitudes changed on the second upload")
    with tempfile.TemporaryDirectory() as directory:
        # 120 ft is not a whole number of centimetres
        with boot(new, directory) as link:
            upload(link, waypoints(36.576, 400))
            first = fetch(link)
            if len(first) != 401 or any(abs(item[7] - 36.576) > 0.005 for item in first[1:]):
                raise RuntimeError("Altitudes are not within 5 mm")
            upload(link, first)
            if fetch(link) != first:
                raise RuntimeError("Altitudes changed on the second upload")
    with tempfile.TemporaryDirectory() as directory:
        # a full mission written by unmodified firmware at 1002 cm can be written again
        with boot(old, directory) as link:
            upload(link, waypoints(10.02, 654))
            legacy = fetch(link)
        with boot(new, directory) as link:
            upload(link, legacy)
            if fetch(link) != legacy:
                raise RuntimeError("Legacy mission changed")
    print("Altitude checks passed")


def overwrite(new, instance):
    """A mission which fits is accepted over one whose extensions sit in later items."""
    boot = functools.partial(start_sitl, instance=instance)

    def precise(i):
        return (16, 1.75, 5.25, 7.75, 90.125, LOC[0] + i, LOC[1], 100.0)

    def plain(i):
        return (16, 0, 0, 0, 0, LOC[0] + i, LOC[1], 100.0)

    early = [HOME] + [precise(i) for i in range(120)] + [plain(i) for i in range(120, 370)]
    late = [HOME] + [plain(i) for i in range(250)] + [precise(i) for i in range(250, 370)]
    with tempfile.TemporaryDirectory() as directory:
        with boot(new, directory) as link:
            upload(link, late)
            upload(link, early)
            check(link, early)
            upload(link, late)
            check(link, late)
    print("Overwrite checks passed")


def overwritten(old, new, instance):
    """A long mission stored by older firmware over the extension table does not harm later uploads."""
    boot = functools.partial(start_sitl, instance=instance)

    def precise(i):
        return (16, 1.75, 5.25, 7.75, 90.125, LOC[0] + i, LOC[1], 100.0)

    def plain(i):
        return (22, 12, 0, 0, 0, LOC[0] + i, LOC[1], 100.0)

    exact = [HOME] + [precise(i) for i in range(230)]
    for mission in [HOME] + [plain(i) for i in range(500)], [HOME] + [precise(i + 7) for i in range(230)]:
        with tempfile.TemporaryDirectory() as directory:
            with boot(new, directory) as link:
                upload(link, exact)
                check(link, exact)
            with boot(old, directory) as link:
                upload(link, [HOME] + [plain(i) for i in range(500)])
                upload(link, PLAIN)
            with boot(new, directory) as link:
                check(link, PLAIN)
                upload(link, mission)
                check(link, mission)
            with boot(new, directory) as link:
                check(link, mission)
    print("Overwritten table checks passed")


def begin_upload(link, items, sent):
    """Start an upload of the items, send only the first of them and let it time out."""
    link.mav.mission_count_send(1, 1, len(items))
    while True:
        seq = receive(link, ["MISSION_REQUEST", "MISSION_REQUEST_INT"]).seq
        if seq >= sent:
            break
        cmd, *fields = items[seq]
        link.mav.mission_item_int_send(1, 1, seq, M.MAV_FRAME_GLOBAL_RELATIVE_ALT, cmd, 0, 1, *fields)
    end = time.time() + 30
    while time.time() < end:
        msg = link.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
        if msg is not None and "Mission upload timeout" in msg.text:
            return
    raise RuntimeError("The upload did not time out")


def cancelled(old, new, sd_kb, instance):
    """An upload which stops leaves the exact values of the items it did not replace."""
    boot = functools.partial(start_sitl, instance=instance)
    with tempfile.TemporaryDirectory() as directory:
        if sd_kb:
            with boot(old, directory) as link:
                link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, M.MAV_PARAM_TYPE_REAL32)
                receive(link, "PARAM_VALUE")
        with boot(new, directory) as link:
            upload(link, PRECISE)
            begin_upload(link, LEGACY, 0)
            check(link, PRECISE)
            # items 0 to 3 are waypoints; each replacement has the same record
            begin_upload(link, LEGACY, 4)
            mixed = LEGACY[:4] + PRECISE[4:]
            check(link, mixed)
            time.sleep(3)
        with boot(new, directory) as link:
            check(link, mixed)
            upload(link, PRECISE)
            upload(link, LEGACY)
            check(link, LEGACY)
    print("Cancelled upload checks passed")


def ftp_upload(link, items):
    """Upload a whole mission as a file."""
    data = struct.pack("<5H", 0x763D, M.MAV_MISSION_TYPE_MISSION, 0, 0, len(items))
    for seq, (cmd, p1, p2, p3, p4, x, y, z) in enumerate(items):
        data += struct.pack("<4f2if2H6B", p1, p2, p3, p4, x, y, z, seq, cmd, 1, 1,
                            M.MAV_FRAME_GLOBAL_RELATIVE_ALT, 0, 1, M.MAV_MISSION_TYPE_MISSION)
    with tempfile.TemporaryDirectory() as directory:
        path = os.path.join(directory, "mission.dat")
        Path(path).write_bytes(data)
        ftp = mavftp.MAVFTP(link, 1, 1)
        ftp.cmd_put([path, "@MISSION/mission.dat"])
        ret = ftp.process_ftp_reply("CreateFile", timeout=60)
        if ret.error_code != mavftp.FtpError.Success:
            raise RuntimeError("File upload failed: %s" % ret.error_code)


def inexact_warnings(link, action):
    """Count the warnings during an action that exact values were not stored."""
    texts = []

    def hook(_, msg):
        if msg.get_type() == "STATUSTEXT":
            texts.append(msg.text)

    link.message_hooks.append(hook)
    action()
    link.recv_match(type="NONE", blocking=True, timeout=2)
    link.message_hooks.remove(hook)
    return texts.count("Mission: some exact values were not stored")


def full(old, new, instance):
    """Extensions do not reduce the number of items, and what they cannot keep is as before."""
    boot = functools.partial(start_sitl, instance=instance)

    def precise(i):
        return (16, 1.75, 5.25, 7.75, 90.125, LOC[0] + i, LOC[1], 100.0)

    with tempfile.TemporaryDirectory() as directory:
        with boot(old, directory) as link:
            link.mav.mission_count_send(1, 1, 2000)
            if receive(link, "MISSION_ACK").type != M.MAV_MISSION_NO_SPACE:
                raise RuntimeError("Expected no space")
            capacity = 654
            mission = [HOME] + [precise(i) for i in range(capacity - 1)]
            upload(link, mission)
            legacy = fetch(link)
        with boot(new, directory) as link:
            # stored by unmodified firmware
            check(link, legacy)
        for route in upload, ftp_upload:
            with tempfile.TemporaryDirectory() as fresh:
                with boot(new, fresh) as link:
                    if inexact_warnings(link, lambda: route(link, mission)) != 1:
                        raise RuntimeError("Expected one warning")
                    check(link, legacy)
                    # over a mission with a full table
                    part = mission[:350]
                    route(link, part)
                    actual = fetch(link)
                    kept = sum(a == b for a, b in zip(actual[1:], part[1:]))
                    if not 100 < kept < 349 or actual[1:] != part[1:kept + 1] + legacy[kept + 1:350]:
                        raise RuntimeError("Expected the first items to be exact")
                    route(link, mission)
                    check(link, legacy)
                    # a short mission is exact again
                    if inexact_warnings(link, lambda: route(link, mission[:100])) != 0:
                        raise RuntimeError("Unexpected warning")
                    check(link, mission[:100])
                with boot(new, fresh) as link:
                    check(link, mission[:100])
    # a single item, then more items, with a full table
    with tempfile.TemporaryDirectory() as directory:
        with boot(new, directory) as link:
            upload(link, mission[:350])
            before = fetch(link)
            kept = sum(a == b for a, b in zip(before[1:], mission[1:350]))
            last = before[349]
            item = (16, 2.75, 6.25, 8.75, 45.125, *last[5:])
            write_item(link, 349, item)
            actual = fetch(link)
            if actual[:349] != before[:349] or actual[349] != (16, 0, 6, 8, 0, *last[5:]):
                raise RuntimeError("A single item changed others: %s" % (actual[349],))
            # item 1 has an extension already
            write_item(link, 1, item)
            if fetch(link)[1] != item:
                raise RuntimeError("Item 1 is not exact")
            print("%u of 349 items were exact" % kept)
            # each upload has its own warning
            for action in (lambda: ftp_upload(link, mission[:350]), lambda: write_item(link, 349, item)):
                if inexact_warnings(link, action) != 1:
                    raise RuntimeError("Expected one warning for each upload")
    print("Full mission checks passed")


def write_item(link, seq, item, expected=M.MAV_MISSION_ACCEPTED, floats=False):
    link.mav.mission_write_partial_list_send(1, 1, seq, seq)
    receive(link, ["MISSION_REQUEST", "MISSION_REQUEST_INT"])
    cmd, *fields = item
    if floats:
        *fields, x, y, z = fields
        link.mav.mission_item_send(1, 1, seq, M.MAV_FRAME_GLOBAL_RELATIVE_ALT, cmd, 0, 1, *fields, x * 1e-7, y * 1e-7, z)
    else:
        link.mav.mission_item_int_send(1, 1, seq, M.MAV_FRAME_GLOBAL_RELATIVE_ALT, cmd, 0, 1, *fields)
    ack = receive(link, "MISSION_ACK")
    if ack.type != expected:
        raise RuntimeError(ack)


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
        if not sd_kb:
            # No extension table fits alongside all 655 legacy records.
            full = [HOME] + [LEGACY[1 + i % (len(LEGACY) - 1)] for i in range(654)]
            with boot(new, directory) as link:
                upload(link, full)
                check(link, full)
            with boot(old, directory) as link:
                check(link, full)
    print("Precision and per-item invalidation checks passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old", type=Path)
    parser.add_argument("new", type=Path)
    parser.add_argument("--storage", type=int, choices=(0, 64), default=0)
    parser.add_argument("--instance", type=int, default=78)
    parser.add_argument("--mode", default="all",
                        choices=("all", "precision", "wide", "unsupported", "unknown", "altitude", "overwrite", "cancel",
                                 "full", "refused", "overwritten"),
                        help="unsupported expects firmware built without AP_MISSION_EXTENSIONS_ENABLED, "
                        "refused expects Plane built with AP_MISSION_CONDITION_GATE_ENABLED=0")
    args = parser.parse_args()
    old, new = args.old.resolve(), args.new.resolve()
    if args.mode in ("all", "precision"):
        exercise(old, new, args.storage, args.instance)
    if args.mode in ("all", "altitude") and not args.storage:
        altitudes(old, new, args.instance)
    if args.mode in ("all", "overwrite") and not args.storage:
        overwrite(new, args.instance)
    if args.mode in ("all", "overwritten") and not args.storage:
        overwritten(old, new, args.instance)
    if args.mode == "refused":
        refused(old, new, args.storage, args.instance)
    if args.mode in ("all", "full"):
        full(old, new, args.instance)
    if args.mode in ("all", "cancel"):
        cancelled(old, new, args.storage, args.instance)
    if args.mode in ("all", "wide"):
        wide(old, new, args.storage, args.instance)
    if args.mode in ("all", "unknown") and args.storage:
        unknown_version(old, new, args.storage, args.instance)
    if args.mode == "unsupported":
        unsupported(old, new, args.storage, args.instance)
