# AP_FLAKE8_CLEAN
"""Tests for the MAVLink events metadata generator."""

import importlib
import json
import lzma
import os
import re

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]

BASIC_TYPES = {"uint8_t", "int8_t", "uint16_t", "int16_t", "uint32_t", "int32_t", "uint64_t", "int64_t", "float"}


@pytest.fixture
def em(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "Tools/ardupilotwaf"))
    return importlib.import_module("events_metadata")


def logger_header():
    return (ROOT / "libraries/AP_Logger/AP_Logger.h").read_text(encoding="utf-8")


def test_metadata_describes_every_logger_event(em):
    metadata = json.loads(em.generate_json(str(ROOT)))
    assert metadata["version"] == 2
    component = metadata["components"][str(em.COMPONENT_ID)]
    assert component["namespace"] == em.NAMESPACE
    events = component["event_groups"]["default"]["events"]

    text = logger_header()
    expected = {}
    for e in em.parse_enum(text, "LogEvent"):
        expected[str(e.value)] = e.name.lower()
    for s in em.parse_enum(text, "LogErrorSubsystem"):
        expected[str(em.ERROR_SUB_ID_BASE + s.value)] = "error_" + s.name.lower()
    assert {k: v["name"] for k, v in events.items()} == expected

    enums = component["enums"]
    for name in enums:
        assert name.endswith("_t")
    for event in events.values():
        assert 0 < len(event["message"]) <= em.MAX_MESSAGE_LEN
        arguments = event.get("arguments", [])
        for argument in arguments:
            assert argument["type"] in BASIC_TYPES or argument["type"] in enums
        for placeholder in re.findall(r"{(\d+)[^}]*}", event["message"]):
            assert 1 <= int(placeholder) <= len(arguments), event["name"]


def test_ids_match_ap_logger(em):
    '''AP_Logger builds the event ids it sends from the same constants'''
    source = (ROOT / "libraries/AP_Logger/AP_Logger.cpp").read_text(encoding="utf-8")
    component = re.search(r"MAVLINK_EVENT_COMPONENT\s*=\s*1U\s*<<\s*24\s*;", source)
    error_base = re.search(r"MAVLINK_EVENT_ERROR_BASE\s*=\s*(0x[0-9a-fA-F]+)\s*;", source)
    assert component is not None and em.COMPONENT_ID == 1
    assert error_base is not None and int(error_base.group(1), 16) == em.ERROR_SUB_ID_BASE


HEADER = '''
enum class LogEvent : uint8_t {
%s
};
enum class LogErrorSubsystem : uint8_t {
%s
};
enum class LogErrorCode : uint8_t {
    // @Message: failed
    FAILED = 1,
};
'''

GOOD_EVENT = '''    // @Message: armed
    ARMED = 10,'''

GOOD_SUBSYSTEM = '''    // @Message: radio {1}
    // @Codes: FAILED
    RADIO = 2,'''


def test_good_header(em):
    metadata = em.generate(HEADER % (GOOD_EVENT, GOOD_SUBSYSTEM))
    component = metadata["components"][str(em.COMPONENT_ID)]
    events = component["event_groups"]["default"]["events"]
    assert events["10"] == {"name": "armed", "message": "armed"}
    assert events[str(em.ERROR_SUB_ID_BASE + 2)]["arguments"] == [{"type": "radio_error_t", "name": "code"}]
    assert component["enums"]["radio_error_t"]["entries"] == {"1": {"name": "failed", "description": "failed"}}


@pytest.mark.parametrize("log_events,subsystems,error", [
    ("    ARMED = 10,", GOOD_SUBSYSTEM, "missing @Message"),
    ("    // @Message: %s\n    ARMED = 10," % ("x" * 121), GOOD_SUBSYSTEM, "@Message must be"),
    ("    // @Message: armed\n    // @Bogus: x\n    ARMED = 10,", GOOD_SUBSYSTEM, "unknown annotations"),
    (GOOD_EVENT, "    // @Message: radio {1}\n    // @Codes: NOPE\n    RADIO = 2,", "unknown LogErrorCode"),
    (GOOD_EVENT, "    // @Message: radio {1}\n    RADIO = 2,", "exactly one of @Codes and @Argument"),
    (GOOD_EVENT, GOOD_SUBSYSTEM + "\n    // @Message: dangling", "unattached annotations"),
])
def test_bad_annotations_rejected(em, log_events, subsystems, error):
    with pytest.raises(em.EventsMetadataError, match=re.escape(error)):
        em.generate(HEADER % (log_events, subsystems))


def test_romfs_file(em, tmp_path):
    path = tmp_path / em.ROMFS_NAME
    em.write_romfs_file(str(ROOT), str(path))
    assert lzma.decompress(path.read_bytes()) == em.generate_json(str(ROOT))

    # an unchanged file is not rewritten, so its timestamp does not
    # trigger rebuilds
    os.utime(path, ns=(0, 0))
    em.write_romfs_file(str(ROOT), str(path))
    assert path.stat().st_mtime_ns == 0
