"""
Keep the Python dialect modules of the in-tree pymavlink up to date.

 AP_FLAKE8_CLEAN
"""
import fcntl
import glob
import os
import tempfile

from pymavlink.generator import mavparse
from pymavlink.generator.mavgen import mavgen_python_dialect


def refresh(pymavlink_dir):
    """pymavlink generates its git-ignored Python dialect modules the first time they are
    imported and never again, so one generated before a submodule update has the old
    messages.  Regenerate them if they are older than the message definitions.  The lock
    stops two autotest processes starting together from importing a half written file."""
    xmls = glob.glob(os.path.join(pymavlink_dir, "message_definitions", "v1.0", "*.xml"))
    newest_xml = max(os.path.getmtime(xml) for xml in xmls)
    with open(os.path.join(tempfile.gettempdir(), "ardupilot-autotest-pymavlink.lock"), "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        for subdir, wire_protocol in (("v10", mavparse.PROTOCOL_1_0), ("v20", mavparse.PROTOCOL_2_0)):
            dialect = os.path.join(pymavlink_dir, "pymavlink", "dialects", subdir, "all.py")
            if os.path.exists(dialect) and os.path.getmtime(dialect) < newest_xml:
                os.unlink(dialect)
                mavgen_python_dialect("all", wire_protocol)
