#!/usr/bin/env python3
"""Downgrade a large SD mission to unmodified firmware and upgrade it again."""
# AP_FLAKE8_CLEAN

import argparse
import functools
import shutil
import tempfile

from pathlib import Path

from mission_storage_compat import boot as start_sitl
from mission_storage_compat import receive
from mission_storage_stress import HOME
from mission_storage_stress import WP
from mission_storage_stress import download
from mission_storage_stress import transfer
from mission_storage_stress import verify
from pymavlink import mavutil

M = mavutil.mavlink
boot = functools.partial(start_sitl, instance=73)

# Older readers keep the file in a 65,535 byte buffer: home and 4,367 records.
LEGACY_LIMIT = 4368


def plain(count):
    return [HOME] + [(WP, 0, 0)] * (count - 1)


def clone(source, name, base):
    target = Path(base) / name
    shutil.copytree(source, target)
    return target


def exercise(old, new, kb, count, base):
    original = Path(base) / ("original-%u-%u" % (kb, count))
    original.mkdir()
    items = plain(count)
    with boot(new, original) as link:
        link.mav.param_set_send(1, 1, b"BRD_SD_MISSION", kb, M.MAV_PARAM_TYPE_REAL32)
        if receive(link, "PARAM_VALUE").param_value != kb:
            raise RuntimeError("BRD_SD_MISSION not set")
    with boot(new, original) as link:
        transfer(link, items)
        verify(link, items)
    label = "%u records at %u KiB" % (count, kb)

    # Downgrade with no edit, then upgrade again.
    unedited = clone(original, "unedited", base)
    with boot(old, unedited) as link:
        got = download(link)
        if count <= LEGACY_LIMIT:
            if got != items:
                raise RuntimeError("Older firmware did not load %s" % label)
        elif got not in ([], [HOME]):
            raise RuntimeError("Older firmware loaded part of %s" % label)
    with boot(new, unedited) as link:
        verify(link, items)
    print("Passed downgrade and upgrade of %s without edits" % label, flush=True)

    # An older reader's clear or replacement of a mission it loaded must persist.
    # Its replacement of one it could not load must too.
    cleared = clone(original, "cleared", base)
    with boot(old, cleared) as link:
        link.mav.mission_clear_all_send(1, 1)
        receive(link, "MISSION_ACK")
    with boot(new, cleared) as link:
        # An older reader which could not load the mission has nothing to
        # clear and saves nothing, so the stored mission is still there.
        verify(link, [] if count <= LEGACY_LIMIT else items)
    replacement = plain(4)
    replaced = clone(original, "replaced", base)
    with boot(old, replaced) as link:
        transfer(link, replacement)
    with boot(new, replaced) as link:
        verify(link, replacement)
    print("Passed legacy clear and replacement of %s" % label, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old", type=Path, help="unmodified firmware")
    parser.add_argument("new", type=Path)
    parser.add_argument("--sizes", type=int, nargs="+", default=[65, 480])
    parser.add_argument("--counts", type=int, nargs="+", default=[LEGACY_LIMIT, LEGACY_LIMIT + 1])
    args = parser.parse_args()
    for kb in args.sizes:
        for count in args.counts:
            with tempfile.TemporaryDirectory() as base:
                exercise(args.old.resolve(), args.new.resolve(), kb, count, base)
    print("Downgrade checks passed")


if __name__ == "__main__":
    main()
