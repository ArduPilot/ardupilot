#!/usr/bin/env python3
"""Check that items which unmodified firmware accepts are accepted, and are exact or as unmodified firmware has them."""
# AP_FLAKE8_CLEAN

import argparse
import math
import tempfile
import time

from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from mission_command_audit import FIELDS
from mission_command_audit import HOME
from mission_command_audit import LOCATION
from mission_command_audit import cases
from mission_command_audit import float32
from mission_command_audit import read
from mission_storage_compat import boot
from mission_storage_compat import receive
from pymavlink import mavutil

M = mavutil.mavlink
RELATIVE = M.MAV_FRAME_GLOBAL_RELATIVE_ALT
VALUES = (-70000, -300, -181, -5, -0.5, 0.004, 0.5, 1.5, 89.75, 90.5, 128, 200.25, 255.5, 256, 361, 400, 655.36, 2561,
          32768, 65535, 70000, 1000000, math.nan)
INTEGERS = (-70000, -32769, -328, -1, 3, 255, 256, 328, 32768)


def items():
    """The items of the command audit, then each with one parameter changed."""
    seen = set()
    for _, variant, item in cases():
        candidates = [item]
        if variant == 1:
            for pos in 2, 3, 4, 5:
                candidates += [item[:pos] + (float32(v),) + item[pos + 1:] for v in VALUES]
            if item[1] != RELATIVE:
                for pos in 6, 7:
                    candidates += [item[:pos] + (v,) + item[pos + 1:] for v in INTEGERS]
                candidates += [item[:8] + (float32(v),) for v in VALUES]
        for candidate in candidates:
            if repr(candidate) not in seen:
                seen.add(repr(candidate))
                yield candidate


def send(link, seq, item):
    cmd, frame, *values = item
    link.mav.mission_item_int_send(1, 1, seq, frame, cmd, 0, 1, *values)


def write(link, first, mission):
    """Write these items from first on, or a whole mission if first is zero."""
    for _ in range(10):
        while link.recv_match(blocking=False) is not None:
            pass
        if first == 0:
            link.mav.mission_count_send(1, 1, len(mission))
        else:
            link.mav.mission_write_partial_list_send(1, 1, first, first + len(mission) - 1)
        while True:
            msg = receive(link, ["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"])
            if msg.get_type() == "MISSION_ACK":
                break
            send(link, msg.seq, mission[msg.seq - first])
        # a request which was repeated is answered twice
        if msg.type != M.MAV_MISSION_INVALID_SEQUENCE:
            return msg.type
    raise RuntimeError("Too many repeated requests")


def answers(binary, directory, model, instance, todo):
    """Write each item on its own, and read it back if it was accepted."""
    with boot(binary, directory, instance=instance, model=model) as link:
        # values which no integer can hold must not stop the simulation
        for name, value in (b"SIM_FLOAT_EXCEPT", 0), (b"BRD_SD_MISSION", 64):
            link.mav.param_set_send(1, 1, name, value, M.MAV_PARAM_TYPE_REAL32)
            receive(link, "PARAM_VALUE")
    results = []
    with boot(binary, directory, instance=instance, model=model) as link:
        time.sleep(3)
        plain = (16, RELATIVE, 0, 0, 0, 0, *LOCATION)
        ack = write(link, 0, [HOME, plain, plain, plain])
        if ack != M.MAV_MISSION_ACCEPTED:
            raise RuntimeError("%s refused the first mission: %u" % (binary, ack))
        for item in todo:
            ack = write(link, 1, [item])
            results.append((ack, read(link, 1) if ack == M.MAV_MISSION_ACCEPTED else None))
            link.mav.mission_ack_send(1, 1, 0)
    return results


def records(binary, directory, model, instance, mission):
    """The records of one mission of all these items."""
    with boot(binary, directory, instance=instance, model=model) as link:
        time.sleep(3)
        if write(link, 0, [HOME] + mission) != M.MAV_MISSION_ACCEPTED:
            raise RuntimeError("Mission refused")
        # the file is written back some time after the acknowledgement
        time.sleep(6)
    data = (Path(directory) / "mission.stg").read_bytes()
    return [data[4 + 15 * i:19 + 15 * i] for i in range(1, len(mission) + 1)]


def same(a, b):
    return all(x == y or (math.isnan(x) and math.isnan(y)) for x, y in zip(a, b))


def compare(item, before, after):
    """Whether every value is exact, or else as unmodified firmware has it."""
    if same(item[:1] + item[2:], after[:1] + after[2:]):
        return "exact"
    if before[1] != after[1]:
        return "CHANGED"
    for sent, old, new in zip(item[2:8], before[2:8], after[2:8]):
        if not same([sent], [new]) and not same([old], [new]):
            return "CHANGED"
    # altitudes are rounded to centimetres instead of truncated
    if item[1] == RELATIVE:
        kept = abs(item[8] - after[8]) <= 0.0051
    else:
        kept = same(item[8:], after[8:]) or same(before[8:], after[8:])
    return "partly exact or as before" if kept else "CHANGED"


def same_record(item, old, new):
    if item[1] != RELATIVE:
        return old == new
    # three flags say which optional parameters were not given, and the
    # altitude is rounded instead of truncated
    altitude = [int.from_bytes(record[4:7], "little", signed=True) for record in (old, new)]
    unused = 0x42 | (0x80 if item[0] in (21, 36, 85) else 0)
    return (old[:3] == new[:3] and old[3] & ~unused == new[3] & ~unused and old[7:] == new[7:] and
            abs(altitude[0] - altitude[1]) <= 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old", type=Path, help="unmodified firmware")
    parser.add_argument("new", type=Path)
    parser.add_argument("--model", default="plane")
    parser.add_argument("--instance", type=int, default=90, help="the first of twice as many as there are jobs")
    parser.add_argument("--jobs", type=int, default=5)
    args = parser.parse_args()
    todo = list(items())
    print("%u items" % len(todo), flush=True)
    with tempfile.TemporaryDirectory() as directory, ThreadPoolExecutor(2 * args.jobs) as pool:
        def each(function, missions):
            """Run a function on both builds for each of these lists, and join the results."""
            def run(job):
                build, i = job
                path = Path(directory) / ("%u-%u" % (build, i))
                path.mkdir(exist_ok=True)
                binary = (args.old, args.new)[build].resolve()
                return function(binary, path, args.model, args.instance + 2 * i + build, missions[i])
            results = list(pool.map(run, [(build, i) for build in (0, 1) for i in range(len(missions))]))
            half = len(missions)
            return sum(results[:half], []), sum(results[half:], [])

        old, new = each(answers, [todo[i::args.jobs] for i in range(args.jobs)])
        todo = sum((todo[i::args.jobs] for i in range(args.jobs)), [])
        # a jump depends on the length of the mission
        accepted = [item for item, (first, _), (second, _) in zip(todo, old, new)
                    if first == second == M.MAV_MISSION_ACCEPTED and item[0] != 177]
        old_records, new_records = each(records, [accepted[i::args.jobs] for i in range(args.jobs)])
        accepted = sum((accepted[i::args.jobs] for i in range(args.jobs)), [])
    counts = Counter()
    failures = []
    for item, (old_ack, before), (new_ack, after) in zip(todo, old, new):
        if old_ack != M.MAV_MISSION_ACCEPTED:
            result = "refused by both" if new_ack != M.MAV_MISSION_ACCEPTED else "newly accepted"
        elif new_ack != M.MAV_MISSION_ACCEPTED:
            result = "NEWLY REFUSED"
        else:
            result = compare(item, before, after)
        counts[result] += 1
        if result.isupper():
            failures.append("%s: sent %s before %s now %s (%s)" % (result, item, before, after, new_ack))
        if result == "newly accepted":
            print("%s: %s" % (result, dict(zip(FIELDS, item))))
    for item, first, second in zip(accepted, old_records, new_records):
        counts["records"] += 1
        if not same_record(item, first, second):
            failures.append("RECORD: %s before %s now %s" % (item, first.hex(), second.hex()))
    print(dict(counts))
    if failures:
        print("\n".join(failures))
        raise RuntimeError("%u differences" % len(failures))
    print("No item is refused or changed")


if __name__ == "__main__":
    main()
