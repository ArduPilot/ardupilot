#!/usr/bin/env python3
"""Seeded editing and interrupted write tests for Plane SITL mission storage."""
# AP_FLAKE8_CLEAN

import argparse
import functools
import itertools
import math
import random
import tempfile
import time

from pathlib import Path

from mission_storage_compat import boot as start_sitl
from mission_storage_compat import receive
from pymavlink import mavutil

boot = functools.partial(start_sitl, instance=72)
M = mavutil.mavlink
WP = M.MAV_CMD_NAV_WAYPOINT
TURNS = M.MAV_CMD_NAV_LOITER_TURNS
TIME = M.MAV_CMD_NAV_LOITER_TIME
HOME = (WP, 0, 0)
EXAMPLES = [
    (WP, 0.75, 301.5, 500.25, -12.5), (WP, 2.25, -50.5, 0.25, None),
    (WP, 0, 0), (TURNS, 0.5, 150), (TURNS, 1.75, -375.5),
    (TURNS, 0, 255.5), (TIME, 0, -1), (TIME, 1, 1),
    (TIME, 3.75, -173.5), (TIME, 0.125, 0), (TIME, 255, 256.25),
]


def transfer(link, items, start=None, stop_before=None, expect_cut=False, expected_ack=M.MAV_MISSION_ACCEPTED):
    if start is None:
        link.mav.mission_count_send(1, 1, len(items))
        start = 0
    else:
        link.mav.mission_write_partial_list_send(1, 1, start, start + len(items) - 1)
    while True:
        msg = receive(link, ["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"])
        if msg.get_type() == "MISSION_ACK":
            if msg.type != expected_ack or stop_before is not None:
                raise RuntimeError(msg)
            return
        if msg.seq == stop_before:
            return
        cmd, p1, p3, *extra = items[msg.seq - start]
        p2, p4 = extra or (0, 0)
        link.mav.mission_item_int_send(1, 1, msg.seq, 3, cmd, 0, 1, p1, p2, p3, math.nan if p4 is None else p4,
                                       -353629380 + msg.seq, 1491650850, 100)
        if expect_cut and msg.seq == start + len(items) - 1:
            return


def download(link):
    link.mav.mission_request_list_send(1, 1)
    count = receive(link, "MISSION_COUNT").count
    items = [HOME] if count else []
    for seq in range(1, count):
        link.mav.mission_request_int_send(1, 1, seq)
        item = receive(link, "MISSION_ITEM_INT")
        if item.seq != seq or item.x != -353629380 + seq or item.y != 1491650850 or item.z != 100:
            raise RuntimeError(item)
        fields = (item.command, item.param1, item.param3)
        if item.command == WP and (item.param2 or item.param4):
            fields += (item.param2, None if math.isnan(item.param4) else item.param4)
        items.append(fields)
    link.mav.mission_ack_send(1, 1, 0)
    return items


def verify(link, expected):
    # a staged install interrupted by a reset is finished by the IO thread after boot
    for _ in range(40):
        actual = download(link)
        if actual == expected:
            return
        time.sleep(0.5)
    if actual != expected:
        raise RuntimeError("Expected %s, got %s" % (expected, actual))


def edit(binary, directory, seed, steps):
    rng = random.Random(seed)
    model = [HOME] + EXAMPLES
    with boot(binary, directory) as link:
        transfer(link, model)
        verify(link, model)
        for step in range(steps):
            action = rng.randrange(5)
            if action == 0 or len(model) < 3:
                model = [HOME] + rng.choices(EXAMPLES, k=rng.randint(2, 16))
                transfer(link, model)
            elif action == 1:
                model = model[:rng.randrange(1, len(model))]
                transfer(link, model)
            elif action == 2:
                model.append(rng.choice(EXAMPLES))
                transfer(link, model)
            else:
                pos = rng.randrange(1, len(model))
                model[pos] = rng.choice(EXAMPLES)
                transfer(link, [model[pos]], start=pos)
            try:
                verify(link, model)
            except RuntimeError as error:
                raise RuntimeError("seed=%u step=%u: %s" % (seed, step, error)) from error
    with boot(binary, directory) as link:
        verify(link, model)
        transfer(link, [HOME] + EXAMPLES)
    with boot(binary, directory) as link:
        verify(link, [HOME] + EXAMPLES)
    print("Passed %u edits and reboot checks, seed=%u" % (steps, seed), flush=True)


def interruption(binary, directory):
    original = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    replacement = [HOME, (TIME, 4.25, 110.5), (TURNS, 3.75, -475.5)]
    with boot(binary, directory) as link:
        transfer(link, original)
    for start, items in [(None, replacement + [HOME]), (1, replacement[1:])]:
        with boot(binary, directory, cut_power=True) as link:
            verify(link, original)
            transfer(link, items, start=start, stop_before=2)
        with boot(binary, directory) as link:
            verify(link, original)
    with boot(binary, directory, cut_power=True) as link:
        transfer(link, replacement)
    with boot(binary, directory) as link:
        verify(link, replacement)
    print("Passed full and partial upload interruptions and immediate post-ACK kill", flush=True)


def torn_writes(binary, directory, sd_kb, legacy):
    # Reconstruct durable prefixes of a replacement at the actual record,
    # extension and trailer boundaries. Simulate loss of the remaining bytes.
    path = Path(directory) / ("mission.stg" if sd_kb else "eeprom.bin")
    before = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    after = [HOME, (TIME, 260.25, -110.5), before[2]]
    with boot(binary, directory) as link:
        transfer(link, before)
    old = path.read_bytes()
    # StorageAccess caps a 64 KiB file at UINT16_MAX bytes.
    base, end = (0, len(old)) if sd_kb else (1280, 10028 + 5204)
    with boot(binary, directory) as link:
        transfer(link, after[1:2], start=1)
    new = path.read_bytes()
    start = base + 4 + 15
    if old[end-8:end-4] != b"MTB1" or old[start] != TIME or old[start+1] != 8 or new[start+1] != 4:
        raise RuntimeError("Unexpected SITL storage layout")
    # The successful write left its actual redo bytes in the unused gap
    # or sidecar. Reconstruct cuts before and after the one-byte marker.
    image = bytearray(old)
    tag = 255 if sd_kb else 1
    if not sd_kb:
        image[base+64:base+148] = new[base+64:base+148]
    path.write_bytes(image)
    with boot(binary, directory) as link:
        verify(link, before)
    image[base+2] = tag
    # A damaged redo copy must leave the mission unavailable, never
    # silently fall back to a torn record or a legacy approximation.
    path.write_bytes(image)
    redo = Path(directory) / "mission.stg.redo" if sd_kb else path
    valid = redo.read_bytes()
    damaged = bytearray(valid)
    damaged[16 if sd_kb else base+64+16] ^= 1
    redo.write_bytes(damaged)
    with boot(binary, directory) as link:
        if download(link) not in ([], [HOME]):
            raise RuntimeError("Accepted corrupt redo journal")
    redo.write_bytes(valid)
    if legacy and sd_kb <= 64:
        # Downgrading before recovery must expose no executable commands.
        # Restore both the parameter store and mission image for replay.
        params = Path(directory) / "eeprom.bin"
        saved = params.read_bytes()
        image[start:start+2] = new[start:start+2]
        path.write_bytes(image)
        with boot(legacy, directory) as link:
            if download(link) not in ([], [HOME]):
                raise RuntimeError("Legacy reader executed pending records")
        params.write_bytes(saved)
        image[start:start+2] = old[start:start+2]
        print("Passed downgrade with pending marker", flush=True)
    for offset, size in [(start, 0), (start, 2), (start, 15), (end-20, 7),
                         (end-20, 12), (end-8, 5), (end-8, 8)]:
        image[offset:offset+size] = new[offset:offset+size]
        path.write_bytes(image)
        with boot(binary, directory) as link:
            verify(link, after)
        if path.read_bytes()[base:base+4] != old[base:base+4]:
            raise RuntimeError("Recovery did not publish the legacy version")
    with boot(binary, directory) as link:
        verify(link, after)
    print("Passed pre-commit, 7 redo cuts and repeat reboot", flush=True)


def staged_recovery(binary, directory, legacy):
    # A paged file is replaced from a staged image with the pending marker
    # set. Cut the copy at its record, entry and trailer boundaries.
    mission = Path(directory) / "mission.stg"
    staged = Path(directory) / "mission.stg.new"
    params = Path(directory) / "eeprom.bin"
    before = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    after = [HOME, (TIME, 260.25, -110.5), before[2]]
    with boot(binary, directory) as link:
        transfer(link, before)
    old = mission.read_bytes()
    old_params = params.read_bytes()
    end = len(old)
    with boot(binary, directory, cut_after=1) as link:
        transfer(link, after, expect_cut=True)
    # the files as the cut left them: copied, with the marker still set
    new = mission.read_bytes()
    new_params = params.read_bytes()
    stage_image = staged.read_bytes()
    with boot(binary, directory) as link:
        verify(link, after)
    start = 4 + 15
    if old[end-8:end-4] != b"MTB1" or old[start] != TIME or old[start+1] != 8 or new[start+1] != 4:
        raise RuntimeError("Unexpected SITL storage layout")
    # the cut left a complete staged image and a pending marker
    image = bytearray(old)
    image[2] = 253
    states = [(start, 0), (start, 2), (start, 15), (end-20, 7), (end-20, 12), (end-8, 5), (end-8, 8)]
    for offset, size in states:
        image[offset:offset+size] = new[offset:offset+size]
        mission.write_bytes(image)
        staged.write_bytes(stage_image)
        params.write_bytes(old_params)
        with boot(binary, directory) as link:
            verify(link, after)
        if mission.read_bytes()[:4] != old[:4]:
            raise RuntimeError("Recovery did not publish the version")
    with boot(binary, directory) as link:
        verify(link, after)
    print("Passed 7 staged install cuts and repeat reboot", flush=True)
    # No valid image: unavailable and still pending, for older firmware too
    for damage in range(4):
        image = bytearray(old)
        image[2] = 253
        mission.write_bytes(image)
        params.write_bytes(new_params)
        bad = bytearray(stage_image)
        if damage == 0:
            bad[len(old) + 2] ^= 1
        elif damage == 1:
            bad[start + 3] ^= 1
        elif damage == 2:
            bad[len(old):] = bytes(32)
        if damage == 3:
            staged.unlink()
        else:
            staged.write_bytes(bad)
        with boot(binary, directory) as link:
            if download(link) not in ([], [HOME]):
                raise RuntimeError("Installed from a damaged staged image")
        if mission.read_bytes()[:4] != bytes(image[:4]):
            raise RuntimeError("Unavailable mission lost its pending marker")
        if legacy:
            with boot(legacy, directory) as link:
                if download(link) not in ([], [HOME]):
                    raise RuntimeError("Legacy reader loaded a pending mission")
        with boot(binary, directory) as link:
            # the recovery job reports its failure within a second of boot
            time.sleep(2)
            transfer(link, before)
            verify(link, before)
    print("Passed pending marker with a damaged or missing staged image", flush=True)


def count_persistence(binary, directory, legacy):
    # A staged install clears its pending marker only once the saved count is
    # confirmed stored. A slow confirmation delays the ACK, a missing one fails
    # the upload and leaves the install pending for the next boot to finish.
    big = [HOME] + [(TIME, 1.0 + i, 2.0) for i in range(99)]
    small = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5), (TIME, 2.0, 2.0)]
    for before, after in ((big, small), (small, big)):
        with boot(binary, directory) as link:
            transfer(link, before)
        with boot(binary, directory, sync_fault=40) as link:
            transfer(link, after)
            verify(link, after)
        with boot(binary, directory) as link:
            verify(link, after)
            transfer(link, before)
        with boot(binary, directory, sync_fault="fail") as link:
            transfer(link, after, expected_ack=M.MAV_MISSION_ERROR)
        with boot(binary, directory) as link:
            verify(link, after)
        with boot(binary, directory) as link:
            verify(link, after)
        if not legacy:
            continue
        # Older firmware booting at that boundary sees no mixture. It discards
        # the pending mission, which a later boot finds empty.
        with boot(binary, directory) as link:
            transfer(link, before)
        with boot(binary, directory, sync_fault="fail") as link:
            transfer(link, after, expected_ack=M.MAV_MISSION_ERROR)
        with boot(legacy, directory) as link:
            if download(link) not in ([], [HOME]):
                raise RuntimeError("Legacy reader loaded an unconfirmed install")
        with boot(binary, directory) as link:
            if download(link) not in ([], [HOME]):
                raise RuntimeError("Mission mixed after an older boot")
    print("Passed delayed and unconfirmed count persistence, 100 to 4 and 4 to 100 items", flush=True)


def receive_long(link, msg_type, timeout):
    msg = link.recv_match(type=msg_type, blocking=True, timeout=timeout)
    if msg is None:
        raise RuntimeError("Timeout waiting for %s" % msg_type)
    return msg


def statustexts(link, seconds=3):
    texts = []
    end = time.time() + seconds
    while time.time() < end:
        msg = link.recv_match(type="STATUSTEXT", blocking=True, timeout=0.5)
        if msg is not None:
            texts.append(msg.text)
    return texts


def ack_under_pressure(binary, directory):
    # No room for the final ACK while the install ends: the answer must still
    # be the accepted one, sent once, with the install not repeated.
    before = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    after = [HOME, (TIME, 260.25, -110.5), before[2]]
    with boot(binary, directory) as link:
        transfer(link, before)
    with boot(binary, directory, extra_env={"SITL_MISSION_ACK_HOLD_MS": "4000"}) as link:
        transfer(link, after, expect_cut=True)
        # a GCS retrying the last item meanwhile must not start a second install
        link.mav.mission_item_int_send(1, 1, 2, 3, TURNS, 0, 1, 2.5, 0, 375.5, math.nan, -353629378, 1491650850, 100)
        acks = []
        end = time.time() + 6
        while time.time() < end:
            msg = link.recv_match(type="MISSION_ACK", blocking=True, timeout=0.5)
            if msg is not None:
                acks.append(msg.type)
        if acks != [M.MAV_MISSION_ACCEPTED]:
            raise RuntimeError("Expected one accepted ACK, got %s" % acks)
        verify(link, after)
    with boot(binary, directory) as link:
        verify(link, after)
    print("Passed final ACK held back by transmit pressure", flush=True)


def stalled_install(binary, directory):
    # An install which outlives the two-minute protocol timeout: the upload is
    # answered with an error, the job still ends cleanly and the mission is
    # readable and replaceable without a reboot.
    before = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    after = [HOME, (TIME, 260.25, -110.5), before[2]]
    with boot(binary, directory) as link:
        transfer(link, before)
    with boot(binary, directory, extra_env={"SITL_MISSION_INSTALL_STALL_MS": "130000"}) as link:
        transfer(link, after, expect_cut=True)
        ack = receive_long(link, "MISSION_ACK", 90)
        if ack.type != M.MAV_MISSION_ERROR:
            raise RuntimeError("Expected a timeout error ACK, got %s" % ack)
        end = time.time() + 60
        while True:
            try:
                verify(link, after)
                break
            except RuntimeError:
                # unavailable while the job runs
                if time.time() > end:
                    raise
        # the next upload is accepted without a reboot; it stalls the same way
        transfer(link, before, expect_cut=True)
        receive_long(link, "MISSION_ACK", 90)
        end = time.time() + 60
        while True:
            try:
                verify(link, before)
                break
            except RuntimeError:
                if time.time() > end:
                    raise
    print("Passed install outliving the protocol timeout", flush=True)


def recovery_options(binary, directory):
    # CLEAR_ON_BOOT applies after a staged install is recovered on the IO thread
    mission = Path(directory) / "mission.stg"
    before = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    after = [HOME, (TIME, 260.25, -110.5), before[2]]
    with boot(binary, directory) as link:
        link.mav.param_set_send(1, 1, b"MIS_OPTIONS", 1, M.MAV_PARAM_TYPE_REAL32)
        receive(link, "PARAM_VALUE")
        transfer(link, before)
    with boot(binary, directory, cut_after=1) as link:
        transfer(link, after, expect_cut=True)
    if mission.read_bytes()[2] != 253:
        raise RuntimeError("Expected a pending staged install")
    with boot(binary, directory) as link:
        if "Clearing Mission" not in statustexts(link, 6):
            raise RuntimeError("Recovery did not honour CLEAR_ON_BOOT")
        if download(link) not in ([], [HOME]):
            raise RuntimeError("Mission survived CLEAR_ON_BOOT after recovery")
    with boot(binary, directory) as link:
        if download(link) not in ([], [HOME]):
            raise RuntimeError("Mission returned after a second reboot")
    print("Passed CLEAR_ON_BOOT after staged recovery", flush=True)


def internal_slot_253(binary, directory):
    # Journal slot 253 on internal storage is a redo journal, never a staged install
    path = Path(directory) / "eeprom.bin"
    before = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    with boot(binary, directory) as link:
        transfer(link, before)
    image = bytearray(path.read_bytes())
    image[1280+2] = 253
    path.write_bytes(image)
    with boot(binary, directory) as link:
        texts = statustexts(link, 6)
        if any("Mission install" in t for t in texts):
            raise RuntimeError("Internal slot 253 treated as a staged install: %s" % texts)
        if download(link) not in ([], [HOME]):
            raise RuntimeError("Unrecoverable internal journal exposed a mission")
    print("Passed internal journal slot 253", flush=True)


def full_internal(binary, directory):
    # No second copy fits. Legacy firmware must never see a mixture.
    path = Path(directory) / "eeprom.bin"
    full = [HOME] * 655
    with boot(binary, directory, cut_power=True) as link:
        transfer(link, full)
    with boot(binary, directory) as link:
        verify(link, full)
    image = bytearray(path.read_bytes())
    image[1280+2] = 254
    image[1280+19] = TIME
    path.write_bytes(image)
    with boot(binary, directory) as link:
        if download(link) not in ([], [HOME]):
            raise RuntimeError("Interrupted full-capacity update exposed a mixed mission")
        transfer(link, [HOME] + EXAMPLES)
    with boot(binary, directory) as link:
        verify(link, [HOME] + EXAMPLES)
    print("Passed maximum capacity, unavailable recovery and re-upload", flush=True)


def barrier_cuts(binary, directory, sd_kb, flash=False):
    # Change both the command count and the extension count. The test
    # process exits inside the storage barrier, before returning an ACK.
    original = [HOME, (TIME, 8.75, -210.5), (TURNS, 2.5, 375.5)]
    replacement = [HOME, (TIME, 260.25, 110.5), EXAMPLES[0], EXAMPLES[1]]
    launch = functools.partial(boot, binary, directory, flash=flash)
    # The internal HAL also persists MIS_TOTAL for SD missions. A paged file
    # is installed from a staged image, whose only barrier is MIS_TOTAL
    # with the pending marker set, so a reboot completes the replacement.
    cuts = [(1, replacement)] if sd_kb > 64 else [(1, original), (2, replacement)] if sd_kb else [
        (3, original), (4, replacement), (5, replacement), (6, replacement), (7, replacement)]
    with launch() as link:
        transfer(link, original)
    for barrier, expected in cuts:
        with launch(cut_after=barrier) as link:
            transfer(link, replacement, expect_cut=True)
        with launch(cut_power=True) as link:
            verify(link, expected)
            transfer(link, original)
        print("Passed barrier %u flash=%s sd=%u" % (barrier, flash, sd_kb), flush=True)
    if not sd_kb:
        # A complete second copy cannot fit, but a one-record delta can.
        near_full = [HOME] * 640
        with launch() as link:
            transfer(link, near_full)
        near_full[310] = EXAMPLES[0]
        with launch(cut_after=4) as link:
            transfer(link, [near_full[310]], start=310, expect_cut=True)
        with launch() as link:
            verify(link, near_full)
        print("Passed near-full delta recovery flash=%s" % flash, flush=True)
        # A full-size image cannot leave room for a journal. Cut before
        # publication, after the data has reached persistent storage.
        with launch(cut_after=5) as link:
            transfer(link, [HOME] * 655, expect_cut=True)
        with launch() as link:
            if download(link) not in ([], [HOME]):
                raise RuntimeError("Exposed an uncommitted full mission")
            transfer(link, original)
        with launch() as link:
            verify(link, original)
        print("Passed no-journal cut and retry flash=%s" % flash, flush=True)


def location_defaults(binary, directory, flash):
    # Exercise every legal zero/NaN combination through the base records.
    # LOITER_TURNS needs both scaling flags and must decode neither as NaN.
    rows = []
    for command, optional in [(WP, (4,)), (M.MAV_CMD_NAV_LOITER_UNLIM, (4,)),
                              (M.MAV_CMD_NAV_LAND, (4,)), (M.MAV_CMD_NAV_TAKEOFF, (4,)),
                              (M.MAV_CMD_NAV_VTOL_TAKEOFF, (4,)), (M.MAV_CMD_NAV_VTOL_LAND, (3, 4)),
                              (M.MAV_CMD_NAV_ARC_WAYPOINT, (2, 3, 4))]:
        for values in itertools.product((0, math.nan), repeat=len(optional)):
            params = [90 if command == M.MAV_CMD_NAV_ARC_WAYPOINT else 0, 0, 0, 0]
            for number, value in zip(optional, values):
                params[number-1] = value
            rows.append((command, params))
    rows.append((TURNS, [0.5, 0, -370, 0]))
    with boot(binary, directory, flash=flash) as link:
        link.mav.mission_count_send(1, 1, len(rows)+1)
        while True:
            msg = receive(link, ["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"])
            if msg.get_type() == "MISSION_ACK":
                if msg.type != M.MAV_MISSION_ACCEPTED:
                    raise RuntimeError(msg)
                break
            cmd, params = rows[msg.seq-1] if msg.seq else (WP, [0]*4)
            link.mav.mission_item_int_send(1, 1, msg.seq, 3, cmd, 0, 1, *params, -353629380, 1491650850, 100)
    with boot(binary, directory, flash=flash) as link:
        link.mav.mission_request_list_send(1, 1)
        if receive(link, "MISSION_COUNT").count != len(rows)+1:
            raise RuntimeError("Default parameter mission truncated")
        for seq, (cmd, params) in enumerate(rows, 1):
            link.mav.mission_request_int_send(1, 1, seq)
            item = receive(link, "MISSION_ITEM_INT")
            actual = (item.param1, item.param2, item.param3, item.param4)
            if item.seq != seq or item.command != cmd or any(
                    a != b and not (math.isnan(a) and math.isnan(b)) for a, b in zip(actual, params)):
                raise RuntimeError("Expected %s for command %u, got %s" % (params, cmd, item))
        link.mav.mission_ack_send(1, 1, 0)
    print("Passed %u location default and loiter flag cases flash=%s" % (len(rows), flash), flush=True)


def waypoint_compat(binary, legacy, directory, flash):
    launch = functools.partial(boot, directory=directory, flash=flash)
    # 9842 bytes across three internal segments. Home occupies slot zero.
    full = [HOME] + [(WP, 0, 255, 127, 0)] * 654
    path = Path(directory) / "eeprom.bin"

    def records():
        data = path.read_bytes()
        mission = data[1280:3786] + data[5932:8064] + data[10028:15232]
        return mission[:4] + mission[19:4+655*15]

    with launch(legacy) as link:
        transfer(link, full)
        verify(link, full)
    baseline = None if flash else records()
    with launch(binary) as link:
        verify(link, full)
        transfer(link, full)
        transfer(link, full + [HOME], expected_ack=M.MAV_MISSION_NO_SPACE)
        transfer(link, [EXAMPLES[0]], start=1, expected_ack=M.MAV_MISSION_ERROR)
        verify(link, full)
    if not flash and records() != baseline:
        raise RuntimeError("Legacy waypoint bytes changed")
    with launch(legacy) as link:
        verify(link, full)
    default_yaw = [HOME] + [(WP, 0, 255, 127, None)] * 654
    with launch(binary) as link:
        transfer(link, default_yaw)
    with launch(binary) as link:
        verify(link, default_yaw)
        transfer(link, [HOME] + EXAMPLES[:2])
    with launch(legacy) as link:
        verify(link, [HOME, (WP, 0, 255, 255, 0), HOME])
    with launch(binary) as link:
        verify(link, [HOME] + EXAMPLES[:2])
    with launch(legacy) as link:
        transfer(link, [(WP, 0, 25, 15, 0)], start=1)
    with launch(binary) as link:
        # Default yaw survives in the untouched base record. The legacy
        # edit must invalidate the fractional data for both waypoints.
        verify(link, [HOME, (WP, 0, 25, 15, 0), (WP, 0, 0, 0, None)])
        # Exactly one 38-byte overlay fits alongside 653 total records.
        boundary = [HOME, EXAMPLES[0]] + full[2:653]
        transfer(link, boundary)
        transfer(link, boundary + [HOME], expected_ack=M.MAV_MISSION_ERROR)
        verify(link, boundary)
        transfer(link, [full[1]], start=1)
        verify(link, full[:653])
        transfer(link, full)
    with launch(legacy) as link:
        verify(link, full)
    print("Passed legacy 655-slot upgrade, downgrade, edit and capacity checks flash=%s" % flash, flush=True)


def waypoint_versions(binary, previous, directory):
    # A v2 writer must still be understood after upgrading. A mixed v3
    # overlay degrades to the base values on the previous prototype.
    timed = (TIME, 3.75, -173.5)
    with boot(previous, directory) as link:
        transfer(link, [HOME, timed, HOME])
    with boot(binary, directory) as link:
        verify(link, [HOME, timed, HOME])
        transfer(link, [EXAMPLES[0]], start=2)
    with boot(previous, directory) as link:
        verify(link, [HOME, (TIME, 3, -1), (WP, 0, 255, 255, 0)])
    with boot(binary, directory) as link:
        verify(link, [HOME, timed, EXAMPLES[0]])
        transfer(link, [HOME], start=2)
    with boot(previous, directory) as link:
        verify(link, [HOME, timed, HOME])
    print("Passed v2/v3 mixed extension round trip", flush=True)


def prototype_roundtrip(binary, prototype, directory, sd_kb):
    # An image written by the earlier prototype must be read in full, edited,
    # and still read by the prototype, with the same storage size.
    mixed = [HOME] + EXAMPLES
    if sd_kb:
        with boot(prototype, directory) as link:
            link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, M.MAV_PARAM_TYPE_REAL32)
            ack = receive(link, "PARAM_VALUE")
            if ack.param_id != "BRD_SD_MISSION" or ack.param_value != sd_kb:
                raise RuntimeError(ack)
    with boot(prototype, directory) as link:
        transfer(link, mixed)
        verify(link, mixed)
    with boot(binary, directory) as link:
        verify(link, mixed)
        edited = list(mixed)
        edited[3] = (TIME, 0.5, -2.5)
        edited[1] = (WP, 0, 0)
        transfer(link, [edited[1]], start=1)
        transfer(link, [edited[3]], start=3)
        verify(link, edited)
    with boot(prototype, directory) as link:
        verify(link, edited)
    with boot(binary, directory) as link:
        verify(link, edited)
    print("Passed prototype image round trip storage=%u" % sd_kb, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--seed", type=int, default=35700)
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--storage", type=int, nargs="+", default=[0, 64, 80])
    parser.add_argument("--legacy", type=Path)
    parser.add_argument("--previous", type=Path)
    parser.add_argument("--prototype", type=Path, help="Earlier prototype that reads the same images")
    parser.add_argument("--instance", type=int, default=72)
    parser.add_argument("--waypoints-only", action="store_true")
    parser.add_argument("--flash-only", action="store_true")
    parser.add_argument("--barriers-only", action="store_true")
    args = parser.parse_args()
    binary = args.binary.resolve()
    boot.keywords["instance"] = args.instance
    if args.previous:
        with tempfile.TemporaryDirectory() as directory:
            waypoint_versions(binary, args.previous.resolve(), directory)
    if args.prototype:
        for sd_kb in args.storage:
            with tempfile.TemporaryDirectory() as directory:
                prototype_roundtrip(binary, args.prototype.resolve(), directory, sd_kb)
        return
    if args.waypoints_only:
        if not args.legacy:
            parser.error("--waypoints-only requires --legacy")
        with tempfile.TemporaryDirectory() as directory:
            location_defaults(binary, directory, args.flash_only)
            waypoint_compat(binary, args.legacy.resolve(), directory, args.flash_only)
        return
    if args.flash_only:
        with tempfile.TemporaryDirectory() as directory:
            barrier_cuts(binary, directory, 0, flash=True)
        return
    for sd_kb in args.storage:
        print("Testing BRD_SD_MISSION=%u" % sd_kb, flush=True)
        with tempfile.TemporaryDirectory() as directory:
            if sd_kb:
                with boot(binary, directory) as link:
                    link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, M.MAV_PARAM_TYPE_REAL32)
                    ack = receive(link, "PARAM_VALUE")
                    if ack.param_id != "BRD_SD_MISSION" or ack.param_value != sd_kb:
                        raise RuntimeError(ack)
            barrier_cuts(binary, directory, sd_kb)
            if args.barriers_only:
                continue
            edit(binary, directory, args.seed, args.steps)
            interruption(binary, directory)
            if sd_kb > 64:
                staged_recovery(binary, directory, args.legacy.resolve() if args.legacy else None)
                count_persistence(binary, directory, args.legacy.resolve() if args.legacy else None)
                ack_under_pressure(binary, directory)
                stalled_install(binary, directory)
                recovery_options(binary, directory)
            else:
                torn_writes(binary, directory, sd_kb, args.legacy.resolve() if args.legacy else None)
            if not sd_kb:
                full_internal(binary, directory)
                internal_slot_253(binary, directory)


if __name__ == "__main__":
    main()
