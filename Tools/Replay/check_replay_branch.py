#!/usr/bin/env python3

# flake8: noqa

'''
Create a replay log using master branch.
Check out a specified branch, compile and run Replay against replay log
Run check_replay.py over the produced log
'''

import glob
import os
import subprocess
import sys
import re

from pymavlink import DFReader

import check_replay

sys.path.append(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
from build_script_base import BuildScriptBase

class CheckReplayBranch(BuildScriptBase):
    def __init__(self, master='master', no_clean=False, no_debug=False, vehicles=()):
        super().__init__()
        self.master = master
        self.no_clean = no_clean
        self.no_debug = no_debug
        self.vehicles = vehicles

    def find_topdir(self):
        here = os.getcwd()
        bits = here.split(os.path.sep)
        while len(bits):
#            print("bits: %s" % str(bits))
            tmp = bits[:]
            tmp.extend([".git"])  # can we look for something more specific?
            flagfile = os.path.sep.join(tmp)
            if os.path.exists(flagfile):
#                print("Found in (%s)" % str(flagfile))
                return os.path.sep.join(bits)
            bits = bits[:-2]
        raise FileNotFoundError()

    def assert_tree_clean(self):
        output = self.run_git(["status", "--porcelain", "--untracked-files=no"], show_output=False)
        if output.strip():
            raise ValueError("Tree is dirty")

    def is_replayable_log(self, logfile_path):
        '''returns true if an XKF1 or NKF1 message appears in first 5000
        messages'''
        dfreader =  DFReader.DFReader_binary(logfile_path, zero_time_base=True);
        seen_log_replay = False
        seen_log_disarmed = False
        while True:
            m = dfreader.recv_match(type='PARM')
            if m is None:
                if not seen_log_replay:
                    return False
                if not seen_log_disarmed:
                    return False
                break
            if m.Name == "LOG_REPLAY":
                if seen_log_replay:
                    return False
                if m.Value != 1:
                    return False
                seen_log_replay = True
            if m.Name == "LOG_DISARMED":
                if seen_log_disarmed:
                    return False
                seen_log_disarmed = True
                if m.Value != 1:
                    return False
        return False

    def is_replay_log(self, logfile_path):
        '''returns true if an XKF1 or NKF1 message appears in first 5000
        messages'''
        dfreader =  DFReader.DFReader_binary(logfile_path, zero_time_base=True);
        count = 0
        while True:
            m = dfreader.recv_match()
            if m is None:
                break
            if m.get_type() == 'XKF1' and m.C >= 100:
                return True
            if m.get_type() == 'NKF1' and m.C >= 100:
                return True
            count += 1
            if count > 5000:
                return False
        return False

    def progress_prefix(self):
        return 'CRB'

    def build_replay(self):
        # explicitly reconfigure; the checkout of the branch after
        # autotest configured on master may have changed the configure
        # files, and waf's auto-reconfigure fails if the branches'
        # configure options differ:
        waf_configure = ["./waf", "configure", "--board", "sitl"]
        if not self.no_debug:
            waf_configure.append("--debug")
        subprocess.check_call(waf_configure)
        subprocess.check_call(["./waf", "replay"])

    def run_replay_on_log(self, logfile_path):
        subprocess.check_call(["./build/sitl/tool/Replay", logfile_path])

    def get_logs(self):
        return sorted(glob.glob("logs/*.BIN"))

    def replay_test_names(self, vehicle):
        '''the vehicle's Replay tests, as the checked-out tree names them'''
        # Copter runs one test per replay scenario (ReplayGPS, ReplayTrim,
        # ...) while the other vehicles have a single Replay test, so ask the
        # tree rather than hard-coding either shape here - autotest.py exits
        # non-zero if it is given a test name the vehicle does not have.
        listing = subprocess.check_output(
            ["Tools/autotest/autotest.py", "--list-subtests-for-vehicle", vehicle],
            text=True,
        )
        names = [x for x in listing.split() if x.startswith("Replay")]
        if "Replay" in names:
            # the unsplit shape.  A tree can carry Replay alongside other
            # Replay-prefixed tests (master has ReplayShortMessage and
            # ReplayOriginFrame today), and this script has always run just
            # Replay there, so keep doing that.
            return ["Replay"]
        if not names:
            raise ValueError(f"{vehicle} has no Replay tests")
        return names

    def run_autotest_replay_on_master(self, vehicle):
        # remember where we were; may be a sha1 if in detached-HEAD state:
        old_branch = self.find_current_git_branch_or_sha1()

        # check out the master branch:
        self.run_git(["checkout", self.master], show_output=False)
        self.run_git(["submodule", "update", "--recursive"], show_output=False)

        # generate logs:
        args = ["Tools/autotest/autotest.py"]

        if self.no_debug:
            args.append("--no-debug")
        else:
            args.append("--debug")

        if self.no_clean:
            args.append("--no-clean")

        tests = ",".join(self.replay_test_names(vehicle))
        args.extend([f"build.{vehicle}", f"test.{vehicle}.{tests}"])

        subprocess.check_call(args) # actually run the test

        # check out the original branch:
        self.run_git(["checkout", old_branch], show_output=False)
        self.run_git(["submodule", "update", "--recursive"], show_output=False)

    def find_replayed_logs(self):
        '''find logs which were replayed in the autotest'''
        replayed_logs = set()
        for logfile_path in self.get_logs():
            self.progress("  Checking %s" % logfile_path)
            dfreader =  DFReader.DFReader_binary(logfile_path, zero_time_base=True);
            while True:
                m = dfreader.recv_match(type='MSG')
                if m is None:
                    break
                match = re.match(r".*Running replay on \(([^)]+)\).*", m.Message)
                if match is None:
                    continue
                replayed_logs.add(match.group(1))
        return sorted(list(replayed_logs))

    def run(self):
        self.topdir = self.find_topdir()
        self.assert_tree_clean()

        os.chdir(self.topdir)
        self.progress("chdir (%s)" % str(self.topdir))

        success = True
        for vehicle in self.vehicles:
            self.progress("Running autotest Replay on %s (%s)" % (self.master, vehicle))
            self.run_autotest_replay_on_master(vehicle)

            # need to check now as running a new test for a new vehicle deletes the logs
            self.progress("Building Replay")
            self.build_replay()
            self.progress("Build of Replay done")

            # check all replayable logs
            self.progress("Finding replayed logs")
            replay_logs = self.find_replayed_logs()

            if len(replay_logs) == 0:
                raise ValueError("Found no Replay logs")
            for log in replay_logs:
                self.progress("Running Replay on (%s)" % log)
                old_logs = self.get_logs()
                self.run_replay_on_log(log)
                new_logs = self.get_logs()
                delta = [x for x in new_logs if x not in old_logs]
                if len(delta) != 1:
                    raise ValueError("Expected a single new log")
                new_log = delta[0]
                self.progress("Running check_replay.py on Replay output log: %s" % new_log)

                # run check_replay across Replay log
                if check_replay.check_log(new_log, verbose=True):
                    self.progress("check_replay.py of (%s): OK" % new_log)
                else:
                    self.progress("check_replay.py of (%s): FAILED" % new_log)
                    success = False

            if not success:
                # don't continue to next vehicle so bad logs are still around
                break

        if success:
            self.progress("All OK")
        else:
            self.progress("Failed")

        return success

if __name__ == '__main__':
    from argparse import ArgumentParser
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--master", default='master', help="branch to consider master branch")
    parser.add_argument("--no-clean", action="store_true", help="do not clean SITL before building")
    parser.add_argument("--no-debug", action="store_true", help="do not make built SITL binaries debug binaries")
    parser.add_argument("--vehicle", "-v", nargs="+", default=["Copter", "Plane"], help="vehicle to run Replay test on")

    args = parser.parse_args()

    s = CheckReplayBranch(master=args.master, no_clean=args.no_clean, no_debug=args.no_debug, vehicles=args.vehicle)
    if not s.run():
        sys.exit(1)

    sys.exit(0)
