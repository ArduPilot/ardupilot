"""
Keep the Python dialect modules of the in-tree pymavlink up to date.

 AP_FLAKE8_CLEAN
"""
import contextlib
import fcntl
import glob
import hashlib
import io
import os
import subprocess
import tempfile

from pymavlink.generator import mavparse
from pymavlink.generator.mavgen import Opts
from pymavlink.generator.mavgen import mavgen

GENERATOR_SOURCES = ("mavgen.py", "mavgen_python.py", "mavparse.py", "mavtemplate.py")
STAMP = "# autotest inputs: "


def inputs_digest(pymavlink_dir):
    """a digest of everything a generated dialect depends on"""
    definitions = os.path.join(pymavlink_dir, "message_definitions", "v1.0")
    sources = sorted(glob.glob(os.path.join(glob.escape(definitions), "*.xml")))
    sources += [os.path.join(pymavlink_dir, "pymavlink", "generator", name) for name in GENERATOR_SOURCES]
    digest = hashlib.sha256()
    for source in sources:
        digest.update(os.path.basename(source).encode() + b"\0")
        with open(source, "rb") as f:
            digest.update(f.read())
    return digest.hexdigest()


def stamp_of(dialect):
    """the inputs digest recorded at the end of a generated dialect, or None"""
    try:
        with open(dialect, "rb") as f:
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - 200))
            tail = f.read().decode(errors="replace")
    except OSError:
        return None
    index = tail.rfind(STAMP)
    if index < 0:
        return None
    return tail[index + len(STAMP):].strip()


def generate(pymavlink_dir, subdir, name, wire_protocol, digest):
    """generate the dialect in a temporary directory from the message definitions, then rename it
    into place so an interrupted run cannot leave a truncated module.  The file keeps the dialect's
    own name so the module's DIALECT matches pymavlink's output.  The digest of the inputs, taken
    before generating, is recorded at the end so a change made while generating is noticed next time."""
    definitions = os.path.join(pymavlink_dir, "message_definitions", "v1.0", name + ".xml")
    dialects = os.path.join(pymavlink_dir, "pymavlink", "dialects")
    dialect = os.path.join(dialects, subdir, name + ".py")
    with tempfile.TemporaryDirectory(dir=dialects) as tmpdir:
        partial = os.path.join(tmpdir, name + ".py")
        with contextlib.redirect_stdout(io.StringIO()):
            ok = mavgen(Opts(partial, wire_protocol, language="Python3"), [definitions])
        if not ok:
            raise RuntimeError("could not generate %s" % dialect)
        with open(partial, "a") as f:
            f.write("\n%s%s\n" % (STAMP, digest))
        # the cached bytecode, wherever it is, is only valid for the source's mtime in whole seconds and its
        # size, so make sure a same-size regeneration in the same second does not match it
        if os.path.exists(dialect):
            previous = os.path.getmtime(dialect)
            if int(os.path.getmtime(partial)) <= int(previous):
                os.utime(partial, (previous + 1, previous + 1))
        os.replace(partial, dialect)


def submodule_state(pymavlink_dir):
    """the commits of modules/mavlink and the pymavlink inside it, or None if they cannot be read"""
    commits = []
    for directory in (pymavlink_dir, os.path.join(pymavlink_dir, "pymavlink")):
        try:
            commits.append(subprocess.run(["git", "-C", directory, "rev-parse", "HEAD"], check=True,
                                          capture_output=True, text=True).stdout.strip())
        except (OSError, subprocess.CalledProcessError):
            return None
    return tuple(commits)


def refresh(pymavlink_dir):
    """pymavlink generates its git-ignored Python dialect modules the first time they are
    imported and never again, so one generated before a submodule update has the old
    messages.  Generate the "all" dialect, and the one named by MAVLINK_DIALECT, if it is
    missing or was generated from different message definitions or generator sources.
    The lock on the dialects directory stops two autotest processes starting together
    from importing a half written file."""
    definitions = os.path.join(pymavlink_dir, "message_definitions", "v1.0")
    names = {"all", os.environ.get("MAVLINK_DIALECT", "all")}
    dialects = os.path.join(pymavlink_dir, "pymavlink", "dialects")
    fd = os.open(dialects, os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        digest = inputs_digest(pymavlink_dir)
        for name in sorted(names):
            if not os.path.exists(os.path.join(definitions, name + ".xml")):
                continue
            for subdir, wire_protocol in (("v10", mavparse.PROTOCOL_1_0), ("v20", mavparse.PROTOCOL_2_0)):
                if stamp_of(os.path.join(dialects, subdir, name + ".py")) != digest:
                    generate(pymavlink_dir, subdir, name, wire_protocol, digest)
    finally:
        os.close(fd)
