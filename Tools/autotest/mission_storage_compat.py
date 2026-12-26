#!/usr/bin/env python3
"""Round-trip a single Plane SITL storage image across two real firmware binaries."""
# AP_FLAKE8_CLEAN

import argparse
import os
import subprocess
import tempfile
import time

from contextlib import contextmanager
from pathlib import Path

from pymavlink import mavutil


@contextmanager
def boot(binary, directory, cut_power=False, instance=71, flash=False, cut_after=None, model="plane",
         sync_fault=None, extra_env=None):
    env = os.environ.copy()
    env.update(extra_env or {})
    if sync_fault is not None:
        env["SITL_STORAGE_SYNC_FAULT"] = str(sync_fault)
    if cut_after is not None:
        env["SITL_STORAGE_CUT_AFTER"] = str(cut_after)
    extra = ["--set-storage-posix-enabled", "0", "--set-storage-flash-enabled", "1"] if flash else []
    with subprocess.Popen([binary, "--model", model, "--speedup", "5", "-I%u" % instance,
                           "--home", "-35.362938,149.165085,585,354", *extra], env=env,
                          cwd=directory, stdout=subprocess.DEVNULL) as proc:
        try:
            address = "tcp:127.0.0.1:%u" % (5760 + 10 * instance)
            link = mavutil.mavlink_connection(address, retries=10, source_system=250)
            try:
                if not link.wait_heartbeat(timeout=20):
                    raise RuntimeError("No heartbeat")
                if not link.recv_match(type="HEARTBEAT", condition="HEARTBEAT.system_status >= 3", blocking=True, timeout=20):
                    raise RuntimeError("SITL did not finish booting")
                yield link
                # Give SITL's asynchronous parameter and storage writes time to drain.
                if cut_after is not None:
                    if proc.wait(timeout=10) != 86:
                        raise RuntimeError("Did not reach requested storage barrier")
                elif cut_power:
                    proc.kill()
                else:
                    time.sleep(1)
            finally:
                link.close()
        finally:
            proc.terminate()
            proc.wait(timeout=10)


def receive(link, types):
    msg = link.recv_match(type=types, blocking=True, timeout=10)
    if msg is None:
        raise RuntimeError("Timeout waiting for %s" % types)
    return msg


def upload(link, turns, radius, offset=0, command=18):
    link.mav.mission_count_send(1, 1, 4)
    while True:
        msg = receive(link, ["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"])
        if msg.get_type() == "MISSION_ACK":
            if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                raise RuntimeError(msg)
            break
        seq = msg.seq
        cmd, p1, p3 = [(16, 0, 0), (16, 0, 0), (command, turns, radius), (18, 0.5, 100)][seq]
        link.mav.mission_item_int_send(1, 1, seq, 3, cmd, 0, 1, p1, 0, p3, 0,
                                       -353629380 + (offset if seq == 1 else 0), 1491650850, 100)


def check(link, turns, radius, offset=0, command=18):
    link.mav.mission_request_list_send(1, 1)
    count = receive(link, "MISSION_COUNT").count
    if count != 4:
        raise RuntimeError("Expected 4 records, got %u" % count)
    for seq in (1, 2, 3):
        link.mav.mission_request_int_send(1, 1, seq)
        item = receive(link, "MISSION_ITEM_INT")
        if item.seq != seq or item.x != -353629380 + (offset if seq == 1 else 0):
            raise RuntimeError(item)
        if seq >= 2:
            expected = (turns, radius) if seq == 2 else (0.5, 100)
            if item.command != (command if seq == 2 else 18) or (item.param1, item.param3) != expected:
                raise RuntimeError("Expected %s, received %s" % (expected, item))
    link.mav.mission_ack_send(1, 1, 0)
    print("Verified cmd=%u p1=%s radius=%s offset=%u" % (command, turns, radius, offset), flush=True)


def exercise(old, new, sd_kb, previous=None):
    print("Testing BRD_SD_MISSION=%u" % sd_kb, flush=True)
    with tempfile.TemporaryDirectory() as directory:
        if sd_kb:
            with boot(old, directory) as link:
                link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", sd_kb, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
                ack = receive(link, "PARAM_VALUE")
                if ack.param_id != "BRD_SD_MISSION" or ack.param_value != sd_kb:
                    raise RuntimeError(ack)
        if previous:
            with boot(previous, directory) as link:
                upload(link, 2.25, 303.5)
            with boot(new, directory) as link:
                check(link, 2.25, 303.5)
        with boot(old, directory) as link:
            upload(link, 3, 1000)
        with boot(new, directory) as link:
            check(link, 3, 1000)
            upload(link, 1.5, -375.5)
            check(link, 1.5, -375.5)
        with boot(old, directory) as link:
            check(link, 1, -370)
        with boot(new, directory) as link:
            check(link, 1.5, -375.5)
        # Byte-identical rewrites by old firmware cannot be distinguished
        # from an unchanged mission. Document this limitation explicitly.
        with boot(old, directory) as link:
            upload(link, 1, -370)
        with boot(new, directory) as link:
            check(link, 1.5, -375.5)
        # Old firmware changing another item leaves this item's precision.
        with boot(old, directory) as link:
            upload(link, 1, -370, 100)
        with boot(new, directory) as link:
            check(link, 1.5, -375.5, 100)
            upload(link, 2.75, 1005)
        if sd_kb:
            path = Path(directory) / "mission.stg"
            data = bytearray(path.read_bytes())
            if data[-8:-4] != b"MTB1":
                raise RuntimeError("Missing extension table")
            # damage the entry of item 2 only
            data[-11] ^= 1
            path.write_bytes(data)
            with boot(new, directory) as link:
                check(link, 2, 1000)
        timed = mavutil.mavlink.MAV_CMD_NAV_LOITER_TIME
        with boot(new, directory) as link:
            upload(link, 8.75, -210.5, command=timed)
            check(link, 8.75, -210.5, command=timed)
        with boot(old, directory) as link:
            check(link, 8, -1, command=timed)
        with boot(new, directory) as link:
            check(link, 8.75, -210.5, command=timed)
        with boot(old, directory) as link:
            upload(link, 8, -1, 100, command=timed)
        with boot(new, directory) as link:
            check(link, 8.75, -210.5, 100, command=timed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old", type=Path)
    parser.add_argument("new", type=Path)
    parser.add_argument("--previous", type=Path, help="Optional turns-only prototype binary")
    args = parser.parse_args()
    old, new = args.old.resolve(), args.new.resolve()
    previous = args.previous.resolve() if args.previous else None
    exercise(old, new, 0, previous)
    exercise(old, new, 64, previous)


if __name__ == "__main__":
    main()
