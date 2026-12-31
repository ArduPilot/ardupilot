'''
AP_FLAKE8_CLEAN
'''

import atexit
import contextlib
import fcntl
import math
import os
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time

import pexpect

RADIUS_OF_EARTH = 6378100.0  # in meters

# List of open terminal windows for macosx
windowID = []


def topdir():
    """Return top of git tree where autotest is running from."""
    d = os.path.dirname(os.path.realpath(__file__))
    assert os.path.basename(d) == 'pysim'
    d = os.path.dirname(d)
    assert os.path.basename(d) == 'autotest'
    d = os.path.dirname(d)
    assert os.path.basename(d) == 'Tools'
    d = os.path.dirname(d)
    return d


def relcurdir(path):
    """Return a path relative to current dir"""
    return os.path.relpath(path, os.getcwd())


def reltopdir(path):
    """Returns the normalized ABSOLUTE path for 'path', where path is a path relative to topdir"""
    return os.path.normpath(os.path.join(topdir(), path))


def run_cmd(cmd, directory=".", show=True, output=False, checkfail=True, env=None):
    """Run a shell command."""
    shell = False
    if not isinstance(cmd, list):
        cmd = [cmd]
        shell = True
    if show:
        print("Running: (%s) in (%s)" % (cmd_as_shell(cmd), directory,))
    if output:
        return subprocess.Popen(cmd, shell=shell, stdout=subprocess.PIPE, cwd=directory, env=env).communicate()[0]
    elif checkfail:
        return subprocess.check_call(cmd, shell=shell, cwd=directory, env=env)
    else:
        return subprocess.call(cmd, shell=shell, cwd=directory, env=env)


def rmfile(path):
    """Remove a file if it exists."""
    try:
        os.unlink(path)
    except (OSError, FileNotFoundError):
        pass


def deltree(path):
    """Delete a tree of files."""
    run_cmd('rm -rf %s' % path)


def relwaf():
    return "./modules/waf/waf-light"


def waf_configure(board,
                  j=None,
                  debug=False,
                  debug_symbols=False,
                  math_check_indexes=False,
                  coverage=False,
                  ekf_single=False,
                  postype_single=False,
                  force_32bit=False,
                  extra_args: list | None = None,
                  extra_hwdef=None,
                  ubsan=False,
                  ubsan_abort=False,
                  num_aux_imus=0,
                  dronecan_tests=False,
                  extra_defines: dict | None = None,
                  asan=False,
                  waflock=None):

    if extra_args is None:
        extra_args = []
    if extra_defines is None:
        extra_defines = {}

    cmd_configure = [relwaf(), "configure", "--board", board]
    if debug:
        cmd_configure.append('--debug')
    if debug_symbols:
        # -g without -O0: symbols for gdb/valgrind/core dumps at no
        # runtime cost.  waf ignores this when --debug is given, which
        # implies -g anyway.
        cmd_configure.append('--debug-symbols')
    if coverage:
        cmd_configure.append('--coverage')
    if math_check_indexes:
        cmd_configure.append('--enable-math-check-indexes')
    if ekf_single:
        cmd_configure.append('--ekf-single')
    if postype_single:
        cmd_configure.append('--postype-single')
    if force_32bit:
        cmd_configure.append('--force-32bit')
    if ubsan:
        cmd_configure.append('--ubsan')
    if ubsan_abort:
        cmd_configure.append('--ubsan-abort')
    if num_aux_imus > 0:
        cmd_configure.append('--num-aux-imus=%u' % num_aux_imus)
    if dronecan_tests:
        cmd_configure.append('--enable-dronecan-tests')
    if extra_hwdef is not None:
        cmd_configure.extend(['--extra-hwdef', extra_hwdef])
    for nv in extra_defines.items():
        cmd_configure.extend(['--define', "%s=%s" % nv])
    if j is not None:
        cmd_configure.extend(['-j', str(j)])
    pieces = [shlex.split(x) for x in extra_args]
    for piece in pieces:
        cmd_configure.extend(piece)

    configure_env = None
    if waflock is not None:
        # give this configuration its own waf lockfile so it does not
        # usurp the tree's default build directory/board (e.g. a
        # peripheral firmware built mid-test must not cause a later
        # "./waf build" to build the peripheral board)
        configure_env = dict(os.environ)
        configure_env['WAFLOCK'] = waflock
    if asan:
        cmd_configure.append('--asan')
        if not debug:
            cmd_configure.append('--debug')  # waf enforces this; be explicit
        # The compiler is left alone so that CXX/CC, if the caller has set
        # them, reach waf as they would otherwise.  ASAN works with gcc as
        # well as clang, and picking clang here would have a surprising
        # side effect: AP_Networking_Config.h disables
        # AP_NETWORKING_ENABLED for clang on linux, so choosing the
        # compiler silently compiles all of the networking code out of
        # every sanitizer build.

    run_cmd(cmd_configure, directory=topdir(), checkfail=True, env=configure_env)


def waf_clean(waflock=None):
    env = None
    if waflock is not None:
        env = dict(os.environ)
        env['WAFLOCK'] = waflock
    run_cmd([relwaf(), "clean"], directory=topdir(), checkfail=True, env=env)


def waf_build(target=None):
    cmd = [relwaf(), "build"]
    if target is not None:
        cmd.append(target)
    run_cmd(cmd, directory=topdir(), checkfail=True)


@contextlib.contextmanager
def isolated_build_lock():
    """serialise the mid-test builds against each other, machine-wide.

    An isolated build is a full build of an output directory of its
    own, started by one worker while the others are running tests, and
    waf is left to use the whole machine.  Two at once starve every
    SITL on the box: a --parallel run which had a frame rebuild and a
    Replay tool build compiling together lost three unrelated tests at
    the same instant, two to timesync timeouts and one to dropped log
    blocks.  Running them one at a time, each at full width, is both
    kinder and no slower overall.
    """
    lockpath = os.path.join(topdir(), '.lock-autotest-isolated-build')
    with open(lockpath, 'w') as lockfile:
        tstart = time.time()
        try:
            fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            print("Waiting for the isolated-build lock")
            fcntl.flock(lockfile, fcntl.LOCK_EX)
            print("Took the isolated-build lock after %us" % (time.time() - tstart))
        try:
            yield
        finally:
            fcntl.flock(lockfile, fcntl.LOCK_UN)


def build_SITL(
        build_target,
        board='sitl',
        clean=True,
        configure=True,
        coverage=False,
        debug=False,
        debug_symbols=False,
        ekf_single=False,
        extra_configure_args: list | None = None,
        extra_defines: dict | None = None,
        j=None,
        math_check_indexes=False,
        postype_single=False,
        force_32bit=False,
        ubsan=False,
        ubsan_abort=False,
        num_aux_imus=0,
        dronecan_tests=False,
        asan=False,
        waflock=None,
        isolated=False,
        artefact_dst=None,
):
    if extra_configure_args is None:
        extra_configure_args = []
    if extra_defines is None:
        extra_defines = {}

    # isolated: configure and build in a separate output directory with
    # a separate waf lockfile, then copy the built binary to the path in
    # the default build tree callers expect.  For mid-test rebuilds with
    # special configure options (e.g. --enable-PPP): without isolation
    # the configure rewrites the default build tree's stored
    # configuration and every binary built there afterwards inherits the
    # options.
    isolated_builddir = None
    if isolated:
        if isolated is True:
            isolated_builddir = reltopdir('build-frame')
            default_lock = '.lock-waf-frame-build'
        else:
            # a caller may name its own isolation directory so that
            # concurrent isolated builds (e.g. a Replay tool build in
            # one suite and a PPP frame build in another) cannot
            # collide in build-frame
            isolated_builddir = reltopdir(isolated)
            default_lock = '.lock-waf-' + os.path.basename(isolated_builddir)
        extra_configure_args = list(extra_configure_args) + ['--out', isolated_builddir]
        if waflock is None:
            waflock = default_lock

    # configure="auto": (re)configure only when the configuration we
    # want differs from the one the tree last had.  The wanted
    # configuration is fully determined by this function's parameters,
    # so a stamp of them is compared; a missing stamp, a missing board
    # build directory, or any parameter change reconfigures.  This
    # replaces the old --no-configure guesswork: skipping is the
    # common fast path, and a tree configured some other way (a manual
    # ./waf configure, different options) is reconfigured instead of
    # failing with "configure options have changed".
    stampfile = None

    # the lockfile this build will follow: waf builds whatever board
    # the lockfile was last configured for, so the auto-configure
    # decision must notice when some other configure has repointed it
    lockname = waflock
    if lockname is None:
        lockname = '.lock-waf_%s_build' % sys.platform
    lockpath = os.path.join(topdir(), lockname)

    def lock_fingerprint():
        try:
            st = os.stat(lockpath)
            return "%u:%u" % (st.st_mtime_ns, st.st_size)
        except OSError:
            return "missing"

    if configure == "auto":
        wanted = repr(sorted({
            "board": board,
            "debug": debug,
            "debug_symbols": debug_symbols,
            "math_check_indexes": math_check_indexes,
            "ekf_single": ekf_single,
            "postype_single": postype_single,
            "coverage": coverage,
            "force_32bit": force_32bit,
            "ubsan": ubsan,
            "ubsan_abort": ubsan_abort,
            "num_aux_imus": num_aux_imus,
            "dronecan_tests": dronecan_tests,
            "asan": asan,
            "extra_configure_args": extra_configure_args,
            "extra_defines": sorted(extra_defines.items()),
            "waflock": waflock,
        }.items()))
        stampfile = os.path.join(topdir(), "build",
                                 ".autotest-configure-%s" % board)
        try:
            with open(stampfile) as f:
                (have, have_lock) = f.read().split("\n", 1)
        except (OSError, ValueError):
            (have, have_lock) = (None, None)
        configure = (have != wanted or
                     have_lock != lock_fingerprint() or
                     not os.path.exists(os.path.join(topdir(), "build", board)))
        if not configure:
            print("Configuration for %s unchanged; not reconfiguring" % board)

    # one isolated build at a time, machine-wide: see isolated_build_lock()
    with isolated_build_lock() if isolated else contextlib.nullcontext():
        # first configure
        if configure:
            waf_configure(board,
                          j=j,
                          debug=debug,
                          debug_symbols=debug_symbols,
                          math_check_indexes=math_check_indexes,
                          ekf_single=ekf_single,
                          postype_single=postype_single,
                          coverage=coverage,
                          force_32bit=force_32bit,
                          ubsan=ubsan,
                          ubsan_abort=ubsan_abort,
                          extra_defines=extra_defines,
                          num_aux_imus=num_aux_imus,
                          dronecan_tests=dronecan_tests,
                          extra_args=extra_configure_args,
                          asan=asan,
                          waflock=waflock,)
            if stampfile is not None:
                os.makedirs(os.path.dirname(stampfile), exist_ok=True)
                with open(stampfile, "w") as f:
                    f.write(wanted + "\n" + lock_fingerprint())
            elif waflock is None and not isolated:
                # an explicitly-requested configure of the default tree may
                # differ from the stamped one; forget the stamp so the next
                # auto build re-checks.  Isolated/waflocked configures do
                # not touch the default tree's configuration.
                try:
                    os.unlink(os.path.join(topdir(), "build",
                                           ".autotest-configure-%s" % board))
                except OSError:
                    pass

        # then clean
        if clean:
            waf_clean(waflock=waflock)

        # then build
        cmd_make = [relwaf(), "build", "--target", build_target]
        if j is not None:
            cmd_make.extend(['-j', str(j)])
        build_env = None
        if waflock is not None:
            build_env = dict(os.environ)
            build_env['WAFLOCK'] = waflock
        run_cmd(cmd_make, directory=topdir(), checkfail=True, show=True, env=build_env)
        if isolated:
            _copy_frame_artefact(isolated_builddir, board, build_target,
                                 dst=artefact_dst)
    return True


def build_SITL_frame(
        vehicleinfo_key,
        frame,
        extra_configure_args: list | None = None,
        artefact_dst=None,
        periph_artefact_dst=None,
        **build_kwargs,
):
    '''Build the main vehicle SITL plus (when defined) the AP_Periph
    companion for a frame entry in pysim/vehicleinfo.json.

    Reads the frame's `waf_target`, `configure_args`, optional `board`
    (the vehicle build target board, default sitl) and optional
    `periph_board` fields, then runs `build_SITL()` once for the vehicle
    and (if the frame defines a periph_board) once more for the
    companion AP_Periph build. `configure_args` are passed through to
    waf configure for both builds and prepended to any caller-supplied
    `extra_configure_args`.

    `build_kwargs` are forwarded verbatim to `build_SITL()` (e.g. debug,
    clean, j, ...).

    Returns the frame's options dict so callers can read
    `periph_extra_args` / `periph_params_filename` for follow-up work.
    '''
    from pysim import vehicleinfo
    vinfo = vehicleinfo.VehicleInfo()
    frame_opts = vinfo.options[vehicleinfo_key]['frames'][frame]

    # keep these configurations' waf lockfile away from the tree's
    # default one: the vehicle is configured with frame-specific
    # options and the companion is a peripheral board, and letting
    # either rewrite the default lockfile makes the next plain
    # "./waf build" (or autotest --no-configure) silently build with
    # this frame's configuration instead of the tree's
    # each frame gets its own isolation directory and lockfile: under
    # a unified multi-suite pool two frame-building tests can run at
    # once (CircuitStatusScript and PPPPeriph did, and their builds
    # destroyed each other in a shared build-frame).  Per frame and no
    # finer: two tests wanting the same frame at once are kept apart by
    # isolated_build_lock() instead, so that the second finds the
    # objects the first built rather than an empty directory.
    frame_isolation_dir = 'build-frame-%s' % frame
    build_kwargs.setdefault('waflock', '.lock-waf-%s' % frame_isolation_dir)

    configure_args = list(frame_opts.get('configure_args', []))
    if extra_configure_args is not None:
        configure_args += list(extra_configure_args)

    # a frame may name a non-default board (e.g. SITL_Nexus); when it does
    # the vehicle build targets that board, landing in <builddir>/<board>/.
    vehicle_build_kwargs = dict(build_kwargs)
    board = frame_opts.get('board')
    if board is not None:
        vehicle_build_kwargs['board'] = board

    # isolated: the frame's configure args (e.g. --enable-PPP) must not
    # rewrite the default build tree's stored configuration - a Plane
    # suite's PPPPeriph run left build/sitl PPP-enabled, and the Sub
    # network-port tests built after it black-holed all NET traffic
    build_SITL(frame_opts['waf_target'],
               extra_configure_args=configure_args,
               isolated=frame_isolation_dir,
               artefact_dst=artefact_dst,
               **vehicle_build_kwargs)

    periph_board = frame_opts.get('periph_board')
    if periph_board is not None:
        build_SITL('bin/AP_Periph',
                   board=periph_board,
                   extra_configure_args=configure_args,
                   isolated=frame_isolation_dir,
                   artefact_dst=periph_artefact_dst,
                   **build_kwargs)

    return frame_opts


def _copy_frame_artefact(frame_builddir, board, waf_target, dst=None):
    '''copy a binary built in the frame build directory to dst, or by
    default to the same relative location in the default build
    directory.  An explicit dst lets a test deliver the artefact
    straight to its own private binary path: the master binary in the
    default build directory then never changes, so no concurrent
    worker can copy a half-written or wrongly-configured binary.'''
    import shutil
    src = os.path.join(frame_builddir, board, waf_target)
    if dst is None:
        dst = os.path.join(topdir(), 'build', board, waf_target)
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    # unlink first: the destination may be a binary a running SITL was
    # started from, and overwriting it in place fails with ETXTBSY
    try:
        os.unlink(dst)
    except FileNotFoundError:
        pass
    shutil.copy2(src, dst)
    os.chmod(dst, 0o755)


def build_examples(board, j=None, debug=False, debug_symbols=False, clean=False, configure=True,
                   math_check_indexes=False, coverage=False,
                   ekf_single=False, postype_single=False, force_32bit=False, ubsan=False, ubsan_abort=False,
                   num_aux_imus=0, dronecan_tests=False,
                   extra_configure_args: list | None = None,
                   asan=False):
    if extra_configure_args is None:
        extra_configure_args = []

    # first configure
    if configure:
        waf_configure(board,
                      j=j,
                      debug=debug,
                      debug_symbols=debug_symbols,
                      math_check_indexes=math_check_indexes,
                      ekf_single=ekf_single,
                      postype_single=postype_single,
                      coverage=coverage,
                      force_32bit=force_32bit,
                      ubsan=ubsan,
                      ubsan_abort=ubsan_abort,
                      extra_args=extra_configure_args,
                      dronecan_tests=dronecan_tests,
                      asan=asan)

    # then clean
    if clean:
        waf_clean()

    # then build
    cmd_make = [relwaf(), "examples"]
    run_cmd(cmd_make, directory=topdir(), checkfail=True, show=True)
    return True


def build_replay(board, j=None, debug=False, clean=False):
    # first configure
    waf_configure(board, j=j, debug=debug)

    # then clean
    if clean:
        waf_clean()

    # then build
    cmd_make = [relwaf(), "replay"]
    run_cmd(cmd_make, directory=topdir(), checkfail=True, show=True)
    return True


def build_tests(board,
                j=None,
                debug=False,
                debug_symbols=False,
                clean=False,
                configure=True,
                math_check_indexes=False,
                coverage=False,
                ekf_single=False,
                postype_single=False,
                force_32bit=False,
                ubsan=False,
                ubsan_abort=False,
                num_aux_imus=0,
                dronecan_tests=False,
                extra_configure_args: list | None = None,
                asan=False):
    if extra_configure_args is None:
        extra_configure_args = []

    # first configure
    if configure:
        waf_configure(board,
                      j=j,
                      debug=debug,
                      debug_symbols=debug_symbols,
                      math_check_indexes=math_check_indexes,
                      ekf_single=ekf_single,
                      postype_single=postype_single,
                      coverage=coverage,
                      force_32bit=force_32bit,
                      ubsan=ubsan,
                      ubsan_abort=ubsan_abort,
                      num_aux_imus=num_aux_imus,
                      dronecan_tests=dronecan_tests,
                      extra_args=extra_configure_args,
                      asan=asan,)

    # then clean
    if clean:
        waf_clean()

    # then build
    run_cmd([relwaf(), "tests"], directory=topdir(), checkfail=True, show=True)
    return True


# list of pexpect children to close on exit
close_list = []


def pexpect_autoclose(p):
    """Mark for autoclosing."""
    close_list.append(p)


def pexpect_close(p):
    """Close a pexpect child."""

    ex = None
    if p is None:
        print("Nothing to close")
        return
    try:
        p.kill(signal.SIGTERM)
    except IOError as e:
        print("Caught exception: %s" % str(e))
        ex = e
        pass
    if ex is None:
        # give the process some time to go away.  SITL exits within a
        # couple of milliseconds, so poll finely:
        for i in range(100):
            if not p.isalive():
                # the child is gone; pexpect's close() otherwise sleeps
                # for delayafterclose waiting for it:
                p.ptyproc.delayafterclose = 0
                p.ptyproc.delayafterterminate = 0
                break
            # MAVProxy's SIGTERM handler only sets a flag; its main
            # thread is blocked reading stdin via readline, and that
            # read is restarted once the handler returns (PEP 475), so
            # the flag goes unnoticed until some input arrives.  Feed it
            # a newline to release the read.  We do this each time
            # around the loop as the first newline can arrive before the
            # signal has been handled.  Other children do not read
            # stdin, so this is harmless to them:
            try:
                p.send("\n")
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.01)
    try:
        p.close()
    except Exception:  # noqa: BLE001
        pass
    try:
        p.close(force=True)
    except Exception:  # noqa: BLE001
        pass
    if p in close_list:
        close_list.remove(p)


def pexpect_close_all():
    """Close all pexpect children."""
    for p in close_list[:]:
        pexpect_close(p)


def pexpect_drain(p):
    """Drain any pending input."""
    try:
        p.read_nonblocking(1000, timeout=0)
    except Exception:  # noqa: BLE001
        pass


def pexpect_drain_all(p, limit=1024*1024):
    """Read everything the child has written so far.

    pexpect_drain() takes at most 1000 bytes a call.  When the child has
    exited, whatever it wrote last is still in the pty, and closing the
    child throws it away - for a SITL run with SITL_PANIC_EXIT, that is
    its PANIC: line and stack trace.  limit stops a child which is still
    writing from keeping us here."""
    total = 0
    while total < limit:
        try:
            data = p.read_nonblocking(65536, timeout=0)
        except Exception:  # noqa: BLE001 - TIMEOUT, EOF or already closed
            return
        if not data:
            return
        total += len(data)


def cmd_as_shell(cmd):
    return (" ".join(['"%s"' % x for x in cmd]))


def make_safe_filename(text):
    """Return a version of text safe for use as a filename."""
    r = re.compile("([^a-zA-Z0-9_.+-])")
    text.replace('/', '-')
    filename = r.sub(lambda m: str(hex(ord(str(m.group(1))))).upper(), text)
    return filename


def valgrind_log_filepath(binary, model):
    if model is None:
        model = 'None'
    return make_safe_filename('%s-%s-valgrind.log' % (os.path.basename(binary), model,))


def asan_log_filepath(binary, model):
    if model is None:
        model = 'None'
    # ASAN appends .<pid> to this path; glob with asan_log_filepath(...)+".*"
    return make_safe_filename('%s-%s-asan' % (os.path.basename(binary), model))


def kill_screen_gdb():
    cmd = ["screen", "-X", "-S", "ardupilot-gdb", "quit"]
    subprocess.Popen(cmd)


def kill_mac_terminal():
    for window in windowID:
        cmd = ("osascript -e \'tell application \"Terminal\" to close "
               "(window(get index of window id %s))\'" % window)
        os.system(cmd)


class FakeMacOSXSpawn(object):
    """something that looks like a pspawn child so we can ignore attempts
    to pause (and otherwise kill(1) SITL.  MacOSX using osascript to
    start/stop sitl
    """
    def __init__(self):
        pass

    def progress(self, message):
        print(message)

    def kill(self, sig):
        # self.progress("FakeMacOSXSpawn: ignoring kill(%s)" % str(sig))
        pass

    def isalive(self):
        self.progress("FakeMacOSXSpawn: assuming process is alive")
        return True


class PSpawnStdPrettyPrinter(object):
    '''a fake filehandle-like object which prefixes a string to all lines
    before printing to stdout/stderr.  To be used to pass to
    pexpect.spawn's logfile argument
    '''
    def __init__(self, output=sys.stdout, prefix="stdout"):
        self.output = output
        self.prefix = prefix
        self.buffer = ""

    def close(self):
        self.print_prefixed_line(self.buffer)

    def write(self, data):
        self.buffer += data
        lines = self.buffer.split("\n")
        self.buffer = lines[-1]
        lines.pop()
        for line in lines:
            self.print_prefixed_line(line)

    def print_prefixed_line(self, line):
        print("%s: %s" % (self.prefix, line), file=self.output)

    def flush(self):
        # when we are writing to a file rather than a terminal this is
        # the only thing which gets the last line of a SITL which is
        # about to die onto disk.  pexpect flushes us after each write.
        self.output.flush()


def unix_domain_socket_path(serial, cwd=None):
    if cwd is None:
        cwd = os.getcwd()
    return os.path.join(cwd, "APM-UDS-serial%u" % serial)


def unix_domain_socket_serial_args():
    ret = []
    for serial in [0, 1, 2, 5, 6, 7, 8]:
        path = "uds:APM-UDS-serial%u" % serial
        if serial == 0:
            path += ":wait"
        ret.append("--serial%u=%s" % (serial, path))
    return ret


def unix_domain_socket_rcin_path(cwd=None, offset=0):
    if cwd is None:
        cwd = os.getcwd()
    suffix = "" if offset == 0 else str(offset)
    return os.path.join(cwd, "APM-UDS-rcin%s" % suffix)


class UnixDatagramOutput(object):
    '''a reconnecting Unix domain datagram output'''

    def __init__(self, path):
        if not path:
            raise ValueError("Unix domain socket path must be specified")
        self.path = path
        self.port = None

    def _connect(self):
        port = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            port.connect(self.path)
            port.setblocking(False)
        except OSError:
            port.close()
            return False
        self.port = port
        return True

    def close(self):
        if self.port is not None:
            self.port.close()
            self.port = None

    def write(self, buf):
        if self.port is None and not self._connect():
            return 0
        try:
            return self.port.send(buf)
        except BlockingIOError:
            return 0
        except OSError:
            self.close()
            return 0


def sitl_rcin_connection(device):
    if device.startswith("uds:"):
        return UnixDatagramOutput(device[4:])
    from pymavlink import mavutil
    return mavutil.mavudp(device, input=False)


def gdbserver_port(instance):
    '''port --gdbserver listens on for a SITL at this instance; instance
    0 keeps the historical 3333'''
    return 3333 + instance


def unusable_sitl_instances():
    '''instance numbers whose ports the host operating system has taken.

    A vehicle's MAVLink endpoints sit in a 10-wide block at
    5760+10*instance.  Instance 14's block therefore starts at 5900,
    which on macOS is Screen Sharing: the suite connects to it happily
    and then waits out its timeout for a heartbeat that cannot come.
    '''
    if sys.platform == 'darwin':
        return {14}
    return set()


def parallel_sitl_instances(base_instance, count):
    '''the instance numbers `count` parallel workers will use, starting at
    base_instance and stepping over any the host has taken'''
    unusable = unusable_sitl_instances()
    instances = []
    candidate = base_instance
    while len(instances) < count:
        if candidate not in unusable:
            instances.append(candidate)
        candidate += 1
    return instances


def parallel_sitl_instance_room(base_instance, max_instance):
    '''how many parallel workers fit above base_instance without using an
    instance past max_instance.

    Not max_instance - base_instance: the pool steps over the instances
    the host has taken, so each one inside the range costs a worker.
    '''
    unusable = unusable_sitl_instances()
    return len([n for n in range(base_instance + 1, max_instance + 1)
                if n not in unusable])


def die_with_parent(expected_parent_pid):
    '''preexec_fn which asks the kernel to kill this process when the
    process that started it dies.

    A parallel worker which hangs is SIGKILLed by the dispatcher, which
    runs none of its cleanup, so whatever it started outlives it.  SITL
    happens to notice - its pty hangs up and it exits - but a
    peripheral does not: it is reparented to init and stays on the
    simulation-state multicast group, which has no per-instance offset,
    talking to every peripheral test which runs after it, in this run
    or the next one on the machine.  Measured: a SIGKILLed worker left
    AP_Periph running, reparented, with its ports still held.

    expected_parent_pid is read in the parent, before the fork, because
    of the race the other way: if the parent dies between the fork and
    the prctl() below, the death signal has already been and gone and
    we would sit here orphaned forever.  Comparing getppid() afterwards
    catches exactly that window.

    Best-effort, and deliberately quiet about it:
      - Linux only.  Elsewhere this is a no-op and the previous
        behaviour stands.
      - cleared across a setuid exec, so it does nothing for
        "sudo pppd"; that one still needs killing by hand.
      - not inherited across fork, so a wrapper which forks the real
        inferior (gdbserver, xterm) protects only the wrapper.
    '''
    try:
        import ctypes
        PR_SET_PDEATHSIG = 1
        ctypes.CDLL("libc.so.6").prctl(PR_SET_PDEATHSIG, signal.SIGKILL)
    except Exception:  # noqa: BLE001 - never let this stop a spawn
        return
    if os.getppid() != expected_parent_pid:
        # already orphaned: the signal fired before we asked for it
        os._exit(1)


def start_SITL(binary,
               valgrind=False,
               callgrind=False,
               cwd=None,
               gdb=False,
               gdb_no_tui=False,
               wipe=False,
               home=None,
               model=None,
               speedup=1,
               sim_rate_hz=None,
               defaults_filepath: list | None = None,
               param_defaults=None,  # dictionary
               unhide_parameters=False,
               gdbserver=False,
               breakpoints: list | None = None,
               disable_breakpoints=False,
               customisations: list | None = None,
               lldb=False,
               strace=False,
               enable_fgview=False,
               supplementary=False,
               stdout_prefix=None,
               stdout_file=None,
               asan=False,
               unix_domain_socket=False,
               instance=0,
               sitl_rcin_port=None,
               env: dict | None = None,  # extra environment variables
               ):

    if model is None and not supplementary:
        raise ValueError("model must not be None")

    """Launch a SITL instance."""

    if defaults_filepath is None:
        defaults_filepath = []
    if breakpoints is None:
        breakpoints = []
    if customisations is None:
        customisations = []

    cmd = []
    # pexpect doesn't like pathlib:
    if cwd is not None:
        cwd = str(cwd)
    if not isinstance(binary, str):
        binary = str(binary)
    if (callgrind or valgrind) and os.path.exists('/usr/bin/valgrind'):
        # we specify a prefix for vgdb-pipe because on Vagrant virtual
        # machines the pipes are created on the mountpoint for the
        # shared directory with the host machine.  mmap's,
        # unsurprisingly, fail on files created on that mountpoint.
        vgdb_prefix = os.path.join(tempfile.gettempdir(), "vgdb-pipe")
        log_file = valgrind_log_filepath(binary=binary, model=model)
        cmd.extend([
            'valgrind',
            # adding this option allows valgrind to cope with the overload
            # of operator new
            "--soname-synonyms=somalloc=nouserintercepts",
            '--vgdb-prefix=%s' % vgdb_prefix,
            '-q',
            '--log-file=%s' % log_file])
        if callgrind:
            cmd.extend(["--tool=callgrind"])
    if gdbserver:
        cmd.extend(['gdbserver', 'localhost:%u' % gdbserver_port(instance)])
        if gdb:
            # attach gdb to the gdbserver:
            f = open("/tmp/x.gdb", "w")
            f.write("target extended-remote localhost:%u\nc\n" % gdbserver_port(instance))
            for breakingpoint in breakpoints:
                f.write("b %s\n" % (breakingpoint,))
            if disable_breakpoints:
                f.write("disable\n")
            f.close()
            run_cmd('screen -d -m -S ardupilot-gdbserver '
                    'bash -c "gdb -x /tmp/x.gdb"')
    elif gdb:
        f = open("/tmp/x.gdb", "w")
        f.write("set pagination off\n")
        for breakingpoint in breakpoints:
            f.write("b %s\n" % (breakingpoint,))
        if disable_breakpoints:
            f.write("disable\n")
        if not gdb_no_tui:
            f.write("tui enable\n")
        f.write("r\n")
        f.close()
        if sys.platform == "darwin" and os.getenv('DISPLAY'):
            cmd.extend(['gdb', '-x', '/tmp/x.gdb', '--args'])
        elif os.environ.get('DISPLAY'):
            cmd.extend(['xterm', '-e', 'gdb', '-x', '/tmp/x.gdb', '--args'])
        else:
            cmd.extend(['screen',
                        '-L', '-Logfile', 'gdb.log',
                        '-d',
                        '-m',
                        '-S', 'ardupilot-gdb',
                        'gdb', '--cd', os.getcwd(), '-x', '/tmp/x.gdb', binary, '--args'])
    elif strace:
        cmd.append("strace")
        strace_options = ['-f', '-o', binary + '.strace', '-s', '8000', '-ttt']
        cmd.extend(strace_options)
    elif lldb:
        f = open("/tmp/x.lldb", "w")
        for breakingpoint in breakpoints:
            f.write("b %s\n" % (breakingpoint,))
        if disable_breakpoints:
            f.write("disable\n")
        f.write("settings set target.process.stop-on-exec false\n")
        f.write("process launch\n")
        f.close()
        if sys.platform == "darwin" and os.getenv('DISPLAY'):
            cmd.extend(['lldb', '-s', '/tmp/x.lldb', '--'])
        elif os.environ.get('DISPLAY'):
            cmd.extend(['xterm', '-e', 'lldb', '-s', '/tmp/x.lldb', '--'])
        else:
            raise RuntimeError("DISPLAY was not set")

    cmd.append(binary)

    if defaults_filepath is None:
        defaults_filepath = []
    if not isinstance(defaults_filepath, list):
        defaults_filepath = [defaults_filepath]
    defaults = [reltopdir(path) for path in defaults_filepath]

    if param_defaults is not None:
        text = "".join([f"{name} {value}\n" for (name, value) in param_defaults.items()])
        filepath = tempfile.NamedTemporaryFile(mode="w", delete=False)
        print(text, file=filepath)
        filepath.close()
        defaults.append(str(filepath.name))

    if not supplementary:
        # peripherals take any -I from their customisations; a leading
        # one here would fix their port base first
        cmd.extend(['-I', str(instance)])

    if sitl_rcin_port is not None:
        # the harness allocates RC-in ports three per instance rather
        # than SITL's ten, so say which one explicitly
        cmd.extend(["--rc-in-port", str(sitl_rcin_port)])

    if not supplementary:
        if wipe:
            cmd.append('-w')
        if home is not None:
            cmd.extend(['--home', home])
        if model is not None:
            cmd.extend(['--model', model])
        if speedup is not None and speedup != 1:
            ntf = tempfile.NamedTemporaryFile(mode="w", delete=False)
            print(f"SIM_SPEEDUP {speedup}", file=ntf)
            ntf.close()
            # prepend it so that a caller can override the speedup in
            # passed-in defaults:
            defaults = [ntf.name] + defaults
        if sim_rate_hz is not None:
            cmd.extend(['--rate', str(sim_rate_hz)])
        if unhide_parameters:
            cmd.extend(['--unhide-groups'])
        if unix_domain_socket:
            cmd.extend(unix_domain_socket_serial_args())
            cmd.append("--rc-in-port=uds:APM-UDS-rcin")
        else:
            # somewhere for MAVProxy to connect to.  "pace" holds the
            # simulation back while this port's outbound queue is backed
            # up, as always happens for serial0: without it a loaded
            # machine can advance the simulation many seconds while
            # MAVProxy is not scheduled, and the vehicle's own deadlines
            # (e.g. the mission upload timeout) expire before MAVProxy
            # has a chance to act.  The unix-domain-socket path above
            # takes its arguments from unix_domain_socket_serial_args()
            # and has no equivalent option.
            cmd.append('--serial1=tcp:2:pace')
        if enable_fgview:
            cmd.append("--enable-fgview")

    if len(defaults):
        cmd.extend(['--defaults', ",".join(defaults)])

    cmd.extend(customisations)

    if "--defaults" in customisations:
        raise ValueError("--defaults must be passed in via defaults_filepath keyword argument, not as part of customisation list")  # noqa

    pexpect_logfile_prefix = stdout_prefix
    if pexpect_logfile_prefix is None:
        pexpect_logfile_prefix = os.path.basename(binary)
    if stdout_file is None:
        pexpect_logfile = PSpawnStdPrettyPrinter(prefix=pexpect_logfile_prefix)
    else:
        pexpect_logfile = PSpawnStdPrettyPrinter(output=stdout_file,
                                                 prefix=pexpect_logfile_prefix)

    if (gdb or lldb) and sys.platform == "darwin" and os.getenv('DISPLAY'):
        # on MacOS record the window IDs so we can close them later
        atexit.register(kill_mac_terminal)
        child = None
        mydir = os.path.dirname(os.path.realpath(__file__))
        autotest_dir = os.path.realpath(os.path.join(mydir, '..'))
        runme = [os.path.join(autotest_dir, "run_in_terminal_window.sh"), 'mactest']
        runme.extend(cmd)
        print(cmd)
        out = subprocess.Popen(runme, stdout=subprocess.PIPE, cwd=cwd).communicate()[0]
        out = out.decode('utf-8')
        p = re.compile('tab 1 of window id (.*)')

        tstart = time.monotonic()
        while time.monotonic() - tstart < 5:
            tabs = p.findall(out)

            if len(tabs) > 0:
                break

            time.sleep(0.1)
        # sleep for extra 2 seconds for application to start
        time.sleep(2)
        if len(tabs) > 0:
            windowID.append(tabs[0])
        else:
            print("Cannot find %s process terminal" % binary)
        child = FakeMacOSXSpawn()
    elif gdb and not os.getenv('DISPLAY'):
        spawning_pid = os.getpid()
        subprocess.Popen(cmd, cwd=cwd,
                         preexec_fn=lambda: die_with_parent(spawning_pid))
        atexit.register(kill_screen_gdb)
        # we are expected to return a pexpect wrapped around the
        # stdout of the ArduPilot binary.  Not going to happen until
        # AP gets a redirect-stdout-to-filehandle option.  So, in the
        # meantime, return a dummy:
        return pexpect.spawn("true", ["true"],
                             logfile=pexpect_logfile,
                             encoding='ascii',
                             codec_errors='replace',
                             timeout=5)
    else:
        print("Running: %s" % cmd_as_shell(cmd))

        first = cmd[0]
        rest = cmd[1:]
        spawn_env = dict(os.environ)
        # Tell SITL where to find dumpstack.sh and dumpcore.sh.  It looks
        # for them relative to its working directory, which works for a
        # serial run - that runs in the repo root - but not under
        # --parallel, where each instance runs in its own directory and
        # every lookup misses.  A panic there produces no backtrace at
        # all, which is exactly when one is wanted.
        spawn_env.setdefault('AP_SCRIPTS_DIR_PATH',
                             os.path.abspath(reltopdir('Tools/scripts')))
        if env is not None:
            spawn_env.update(env)
        if asan:
            log_base = asan_log_filepath(binary=binary, model=model)
            existing = spawn_env.get('ASAN_OPTIONS', '')
            # Append our options after any inherited ones so that our
            # log_path and verbosity=0 take precedence (last value wins).
            # verbosity=0 suppresses startup noise that would make the log
            # non-empty even when no errors are detected, and
            # print_suppressions=0 stops the summary of the leaks we
            # deliberately ignore doing the same.
            our_opts = 'log_path=%s:symbolize=1:verbosity=0:print_suppressions=0' % log_base
            spawn_env['ASAN_OPTIONS'] = (existing + ':' + our_opts) if existing else our_opts
            # stop llvm-symbolizer trying to fetch debug info over the
            # network, which blocks for ~90 seconds a frame
            spawn_env['DEBUGINFOD_URLS'] = ''
        spawning_pid = os.getpid()
        child = pexpect.spawn(str(first), rest, logfile=pexpect_logfile, encoding='ascii',
                              codec_errors='replace', timeout=5, cwd=cwd, env=spawn_env,
                              preexec_fn=lambda: die_with_parent(spawning_pid))
        pexpect_autoclose(child)
    if gdb or lldb:
        # if we run GDB we do so in an xterm.  "Waiting for
        # connection" is never going to appear on xterm's output.
        # ... so let's give it another magic second.
        time.sleep(1)
        # TODO: have a SITL-compiled ardupilot able to have its
        # console on an output fd.
    else:
        child.expect('Waiting for ', timeout=300)
    return child


def mavproxy_cmd():
    """return path to which mavproxy to use"""
    return os.getenv('MAVPROXY_CMD', 'mavproxy.py')


def MAVProxy_version():
    """return the current version of mavproxy as a tuple e.g. (1,8,8)"""
    command = "%s --version" % mavproxy_cmd()
    output = subprocess.Popen(command, shell=True, stdout=subprocess.PIPE).communicate()[0]
    output = output.decode('ascii')
    match = re.search("MAVProxy Version: ([0-9]+)[.]([0-9]+)[.]([0-9]+)", output)
    if match is None:
        raise ValueError("Unable to determine MAVProxy version from (%s)" % output)
    return int(match.group(1)), int(match.group(2)), int(match.group(3))


def mavproxy_python():
    """return the interpreter which runs mavproxy_cmd(), as an argv list.

    MAVPROXY_CMD can name a MAVProxy installed somewhere other than the
    interpreter running the test suite - a virtualenv, say - so
    importing MAVProxy here would answer questions about the wrong
    MAVProxy.  Take the interpreter out of the script's shebang line
    instead.  Returns None if it can't be worked out.
    """
    path = shutil.which(mavproxy_cmd())
    if path is None:
        return None
    try:
        with open(path, "rb") as f:
            first_line = f.readline()
    except OSError:
        return None
    if not first_line.startswith(b"#!"):
        # not a script at all; a compiled wrapper, perhaps
        return None
    return shlex.split(first_line[2:].strip().decode("utf-8"))


def MAVProxy_ftp_module_has_command(command):
    """return True if MAVProxy's ftp module implements "ftp <command>".

    Asks the MAVProxy which mavproxy_cmd() will run, not the one this
    process happens to be able to import.  Returns None if that can't be
    asked.
    """
    python = mavproxy_python()
    if python is None:
        return None
    program = (
        "from MAVProxy.modules import mavproxy_ftp;"
        "print(hasattr(mavproxy_ftp.FTPModule, %s))" % repr("cmd_%s" % command)
    )
    try:
        completed = subprocess.run(
            python + ["-c", program],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            timeout=60,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if completed.returncode != 0:
        return None
    return completed.stdout.decode("ascii").strip() == "True"


def start_MAVProxy_SITL(atype,
                        aircraft=None,
                        setup=False,
                        master=None,
                        options: list | None = None,
                        sitl_rcin_port: int | str = 5501,
                        pexpect_timeout=60,
                        logfile=sys.stdout):
    """Launch mavproxy connected to a SITL instance."""
    if options is None:
        options = []

    if master is None:
        raise ValueError("Expected a master")

    local_mp_modules_dir = os.path.abspath(
        os.path.join(__file__, '..', '..', '..', 'mavproxy_modules'))
    env = dict(os.environ)
    old = env.get('PYTHONPATH', None)
    env['PYTHONPATH'] = local_mp_modules_dir
    if old is not None:
        env['PYTHONPATH'] += os.path.pathsep + old

    cmd = []
    cmd.append(mavproxy_cmd())
    cmd.extend(['--master', master])
    if isinstance(sitl_rcin_port, int):
        sitl_rcin_endpoint = "localhost:%u" % sitl_rcin_port
    else:
        sitl_rcin_endpoint = sitl_rcin_port
    cmd.extend(['--sitl', sitl_rcin_endpoint])
    if setup:
        cmd.append('--setup')
    if aircraft is None:
        aircraft = 'test.%s' % atype
    cmd.extend(['--aircraft', aircraft])
    cmd.extend(options)
    cmd.extend(['--default-modules', 'misc,wp,rally,fence,param,arm,mode,rc,cmdlong,output'])

    print("PYTHONPATH: %s" % str(env['PYTHONPATH']))
    print("Running: %s" % cmd_as_shell(cmd))

    # the vehicle's boot banner includes a statustext carrying the
    # firmware hash, which is not ASCII.  Replace what we cannot decode
    # rather than throwing UnicodeDecodeError out of an unrelated expect:
    #     AccelCal (...) ('ascii' codec can't decode byte 0xef in position 611: ...)
    spawning_pid = os.getpid()
    ret = pexpect.spawn(cmd[0], cmd[1:], logfile=logfile, encoding='ascii',
                        codec_errors='replace', timeout=pexpect_timeout, env=env,
                        preexec_fn=lambda: die_with_parent(spawning_pid))
    ret.delaybeforesend = 0
    pexpect_autoclose(ret)
    return ret


def start_PPP_daemon(ips, sockaddr):
    """Start pppd for networking"""

    cmd = "sudo pppd socket %s debug noauth nodetach %s" % (sockaddr, ips)
    cmd = cmd.split()
    print("Running: %s" % cmd_as_shell(cmd))

    spawning_pid = os.getpid()
    ret = pexpect.spawn(cmd[0], cmd[1:], logfile=sys.stdout, encoding='ascii',
                        codec_errors='replace', timeout=30,
                        preexec_fn=lambda: die_with_parent(spawning_pid))
    ret.delaybeforesend = 0
    pexpect_autoclose(ret)
    return ret


def expect_setup_callback(e, callback):
    """Setup a callback that is called once a second while waiting for
       patterns."""
    def _expect_callback(pattern, timeout=e.timeout):
        tstart = time.monotonic()
        while time.monotonic() < tstart + timeout:
            try:
                ret = e.expect_saved(pattern, timeout=1)
                return ret
            except pexpect.TIMEOUT:
                e.expect_user_callback(e)
        # put the pattern in the exception, not just the timeout value.
        # str() of this is all the failure summary gets to show, and
        # "(60)" tells you nothing about what we were waiting for.
        raise pexpect.TIMEOUT("Timed out after %ss looking for %s" %
                              (timeout, pattern))

    e.expect_user_callback = callback
    e.expect_saved = e.expect
    e.expect = _expect_callback


def mkdir_p(directory):
    """Like mkdir -p ."""
    if not directory:
        return
    if directory.endswith("/"):
        mkdir_p(directory[:-1])
        return
    if os.path.isdir(directory):
        return
    mkdir_p(os.path.dirname(directory))
    os.mkdir(directory)


def loadfile(fname):
    """Load a file as a string."""
    f = open(fname, mode='r')
    r = f.read()
    f.close()
    return r


def lock_file(fname):
    """Lock a file."""
    import fcntl
    f = open(fname, mode='w')
    try:
        fcntl.lockf(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        return None
    return f


def check_parent(parent_pid=None):
    """Check our parent process is still alive."""
    if parent_pid is None:
        try:
            parent_pid = os.getppid()
        except OSError:
            pass
    if parent_pid is None:
        return
    try:
        os.kill(parent_pid, 0)
    except OSError:
        print("Parent had finished - exiting")
        sys.exit(1)


def gps_newpos(lat, lon, bearing, distance):
    """Extrapolate latitude/longitude given a heading and distance
    thanks to http://www.movable-type.co.uk/scripts/latlong.html .
    """
    from math import asin
    from math import atan2
    from math import cos
    from math import degrees
    from math import radians
    from math import sin

    lat1 = radians(lat)
    lon1 = radians(lon)
    brng = radians(bearing)
    dr = distance / RADIUS_OF_EARTH

    lat2 = asin(sin(lat1) * cos(dr) +
                cos(lat1) * sin(dr) * cos(brng))
    lon2 = lon1 + atan2(sin(brng) * sin(dr) * cos(lat1),
                        cos(dr) - sin(lat1) * sin(lat2))
    return degrees(lat2), degrees(lon2)


def gps_distance(lat1, lon1, lat2, lon2):
    """Return distance between two points in meters,
    coordinates are in degrees
    thanks to http://www.movable-type.co.uk/scripts/latlong.html ."""
    lat1 = math.radians(lat1)
    lat2 = math.radians(lat2)
    lon1 = math.radians(lon1)
    lon2 = math.radians(lon2)
    dLat = lat2 - lat1
    dLon = lon2 - lon1

    a = math.sin(0.5 * dLat)**2 + math.sin(0.5 * dLon)**2 * math.cos(lat1) * math.cos(lat2)
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
    return RADIUS_OF_EARTH * c


def gps_bearing(lat1, lon1, lat2, lon2):
    """Return bearing between two points in degrees, in range 0-360
    thanks to http://www.movable-type.co.uk/scripts/latlong.html ."""
    lat1 = math.radians(lat1)
    lat2 = math.radians(lat2)
    lon1 = math.radians(lon1)
    lon2 = math.radians(lon2)
    dLon = lon2 - lon1
    y = math.sin(dLon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dLon)
    bearing = math.degrees(math.atan2(y, x))
    if bearing < 0:
        bearing += 360.0
    return bearing


def constrain(value, minv, maxv):
    """Constrain a value to a range."""
    if value < minv:
        value = minv
    if value > maxv:
        value = maxv
    return value


def load_local_module(fname):
    """load a python module from within the ardupilot tree"""
    fname = os.path.join(topdir(), fname)
    import importlib.util
    spec = importlib.util.spec_from_file_location("local_module", fname)
    ret = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ret)
    return ret


def get_git_hash(short=False):
    short_v = "--short=8 " if short else ""
    githash = run_cmd(f'git rev-parse {short_v}HEAD', output=True, directory=reltopdir('.')).strip()
    return githash.decode('utf-8')


if __name__ == "__main__":
    import doctest
    doctest.testmod()
