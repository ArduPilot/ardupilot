# AP_FLAKE8_CLEAN
"""Post-link checks, including failures that --wrap alone cannot catch."""

import importlib
import json
import re
import shutil
import subprocess
import sys

from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def checker(monkeypatch):
    root = Path(__file__).resolve().parents[3]
    monkeypatch.syspath_prepend(str(root / "modules/waf"))
    monkeypatch.syspath_prepend(str(root))
    waf = importlib.import_module("Tools.ardupilotwaf.ardupilotwaf")
    env = waf.ConfigSet.ConfigSet()
    env.NM = [shutil.which("nm") or "nm"]
    env.vehicle_binary = True
    env.SIM_ENABLED = False
    env.NEWLIB_LIBM = "/toolchain/lib/libm.a"
    env.CHECK_MALLOC_WRAPPING = True
    env.LINKFLAGS = ["-Wl,--wrap,malloc"]
    task = waf.check_elf_symbols(env=env)
    task.inputs = [SimpleNamespace(abspath=lambda: "firmware")]
    return waf, task


@pytest.mark.parametrize("flags", [["-Wl,--wrap,malloc"], ["-Wl,--wrap=malloc"],
                                   ["--wrap=malloc"], ["-Wl,--wrap", "-Wl,malloc"]])
def test_wrapped_malloc(checker, monkeypatch, flags):
    waf, task = checker
    task.env.LINKFLAGS = flags
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T __wrap_malloc\n         U malloc@GLIBC_2.2.5\n")
    task.run()


@pytest.mark.parametrize("symbols", [" U __wrap_malloc\n", "00001000 W __wrap_malloc\n",
                                     " U malloc@GLIBC_2.2.5\n"])
def test_wrapper_must_be_defined(checker, monkeypatch, symbols):
    waf, task = checker
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: symbols)
    with pytest.raises(waf.Errors.WafError, match="Missing defined.*__wrap_malloc"):
        task.run()


def test_no_malloc_reference(checker, monkeypatch):
    # e.g. AP_DAL_Standalone only allocates through operator new and calloc
    waf, task = checker
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T _Znwm\n                 U calloc@GLIBC_2.2.5\n")
    task.run()


@pytest.mark.parametrize("symbols", ["", " U _malloc\n", "00001000 W _malloc\n"])
def test_darwin_malloc_must_be_defined(checker, monkeypatch, symbols):
    waf, task = checker
    task.env.DEST_OS = "darwin"
    task.env.LINKFLAGS = []
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: symbols)
    with pytest.raises(waf.Errors.WafError, match="Missing defined zero-filling malloc"):
        task.run()


def test_darwin_defined_malloc(checker, monkeypatch):
    waf, task = checker
    task.env.DEST_OS = "darwin"
    task.env.LINKFLAGS = []
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "0000000100001000 T _malloc\n")
    task.run()


def test_unused_sitl_picolibc_parsers(checker, monkeypatch):
    waf, task = checker
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "sitl"
    task.env.CHECK_MALLOC_WRAPPING = False
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "00001000 T main\n")
    task.run()


@pytest.mark.parametrize("public, implementation", [
    ("atof", "ap_picolibc_atof"),
    ("strtod", "ap_picolibc_strtod"),
    ("strtof", "ap_picolibc_strtof"),
])
@pytest.mark.parametrize("mode", ["sitl", "linux", "esp32"])
def test_parser_requires_picolibc_pair(checker, monkeypatch, public, implementation, mode):
    waf, task = checker
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = mode
    task.env.CHECK_MALLOC_WRAPPING = False
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: " U %s\n" % public)
    with pytest.raises(waf.Errors.WafError, match="Missing Picolibc %s symbols.*%s" % (mode.upper(), implementation)):
        task.run()

    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T %s\n00002000 T %s\n" % (public, implementation))
    task.run()


@pytest.mark.parametrize("implementation", [
    "ap_picolibc_atof",
    "ap_picolibc_strtod",
    "ap_picolibc_strtof",
])
def test_sitl_parser_implementation_without_public_use(checker, monkeypatch, implementation):
    '''an implementation pulled in on its own does not demand a public alias'''
    waf, task = checker
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "sitl"
    task.env.CHECK_MALLOC_WRAPPING = False
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T %s\n" % implementation)
    task.run()


@pytest.mark.parametrize("symbol", ["_vfprintf_r", "_svfprintf_r", "_vfiprintf_r", "_svfiprintf_r"])
def test_esp32_rejects_duplicate_formatter(checker, monkeypatch, symbol):
    waf, task = checker
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "esp32"
    task.env.CHECK_MALLOC_WRAPPING = False
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "00001000 T %s\n" % symbol)
    with pytest.raises(waf.Errors.WafError, match="Newlib printf.*%s" % symbol):
        task.run()


def test_emscripten_skips_elf_symbol_check(checker, monkeypatch):
    _, task = checker
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "sitl"
    task.env.TOOLCHAIN = "emscripten"
    task.env.CHECK_MALLOC_WRAPPING = False
    monkeypatch.setattr(subprocess, "check_output", lambda *a, **kw:
                        pytest.fail("WASM output is not an ELF file"))
    task.run()


@pytest.mark.parametrize("map_contents, error", [
    ("", "Picolibc archive missing"),
    ("/build/modules/picolibc/libc.a(strtod.o)\n", None),
    ("/build/modules/picolibc/libc.a(strtod.o)\n"
     "/toolchain/lib/libstdc++_nano.a(string.o)\n", None),
    ("/build/modules/picolibc/libc.a(strtod.o)\n"
     " *libc_nano.a:*memcpy*(.text*)\n", None),
    ("/toolchain/lib/libc.a(strtod.o)\n", "Unexpected libc archive"),
    ("/toolchain/lib/libc_nano.a(strtod.o)\n", "Forbidden toolchain archive"),
    ("/build/modules/picolibc/libc.a(strtod.o)\n"
     "/toolchain/lib/libm.a(sin.o)\n", None),
    ("/other-toolchain/lib/libm.a(sin.o)\n", "Unexpected libm archive"),
    ("/toolchain/lib/libstdc++.a(string.o)\n", "Forbidden toolchain archive"),
])
@pytest.mark.parametrize("stdcxx", ["stdc++_nano", "stdc++"])
def test_chibios_picolibc_archive_check(checker, monkeypatch, tmp_path, map_contents, error, stdcxx):
    if stdcxx == "stdc++" and "libstdc++.a(" in map_contents:
        # toolchains without the nano C++ runtime link the full one
        map_contents = "/build/modules/picolibc/libc.a(strtod.o)\n" + map_contents
        error = None
    waf, task = checker
    elf = tmp_path / "build" / "bin" / "firmware"
    elf.parent.mkdir(parents=True)
    map_path = tmp_path / "build" / "Linker.map"
    map_path.write_text(map_contents)
    task.inputs = [SimpleNamespace(abspath=lambda: str(elf))]
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "chibios"
    task.env.PICOLIBC_LIB = "/build/modules/picolibc/libc.a"
    task.env.PICOLIBC_STDCXX = stdcxx
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = []
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "00001000 T main\n")
    if error:
        with pytest.raises(waf.Errors.WafError, match=error):
            task.run()
    else:
        task.run()


def _fake_cygwin_path(path, mode):
    # cygpath -u for the Windows paths a native toolchain writes in its map
    assert mode == "-u"
    m = re.match(r"([A-Za-z]):[\\/](.*)", path)
    if m is None:
        return path
    return "/cygdrive/%s/%s" % (m.group(1).lower(), m.group(2).replace("\\", "/"))


@pytest.mark.parametrize("map_contents, error", [
    ("C:/Users/me/My Build/modules/picolibc/libc.a(strtod.o)\n"
     "c:\\program files (x86)\\arm\\lib\\libm.a(sin.o)\n", None),
    ("strtod                                            "
     "C:/Users/me/My Build/modules/picolibc/libc.a(strtod.o)\n", None),
    ("c:/program files (x86)/arm/lib/libc.a(strtod.o)\n", "Unexpected libc archive"),
    ("C:/Users/me/My Build/modules/picolibc/libc.a(strtod.o)\n"
     "d:/other toolchain/lib/libm.a(sin.o)\n", "Unexpected libm archive"),
])
def test_chibios_picolibc_archive_check_windows_paths(checker, monkeypatch, tmp_path, map_contents, error):
    waf, task = checker
    elf = tmp_path / "build" / "bin" / "firmware"
    elf.parent.mkdir(parents=True)
    map_path = tmp_path / "firmware.map"
    map_path.write_text(map_contents)
    task.inputs = [SimpleNamespace(abspath=lambda: str(elf))]
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "chibios"
    task.env.PICOLIBC_LIB = "/cygdrive/c/Users/me/My Build/modules/picolibc/libc.a"
    task.env.PICOLIBC_MAP_PATH = str(map_path)
    task.env.NEWLIB_LIBM = "/cygdrive/c/program files (x86)/arm/lib/libm.a"
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = []
    monkeypatch.setattr(waf, "_cygwin_path", _fake_cygwin_path)
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "00001000 T main\n")
    if error:
        with pytest.raises(waf.Errors.WafError, match=error):
            task.run()
    else:
        task.run()


def test_chibios_picolibc_uses_program_map(checker, monkeypatch, tmp_path):
    waf, task = checker
    elf = tmp_path / "build" / "bin" / "firmware"
    elf.parent.mkdir(parents=True)
    (tmp_path / "build" / "Linker.map").write_text("/toolchain/lib/libc.a(strtod.o)\n")
    program_map = tmp_path / "firmware.map"
    program_map.write_text("/build/modules/picolibc/libc.a(strtod.o)\n")
    task.inputs = [SimpleNamespace(abspath=lambda: str(elf))]
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "chibios"
    task.env.PICOLIBC_LIB = "/build/modules/picolibc/libc.a"
    task.env.PICOLIBC_MAP_PATH = str(program_map)
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = []
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "00001000 T main\n")
    task.run()


@pytest.mark.parametrize("helper", [
    "std::__throw_bad_alloc()",
    "std::__throw_bad_function_call()",
    "std::__throw_future_error(int)",
    "std::__throw_ios_failure(char const*, int)",
    "std::__throw_regex_error(std::regex_constants::error_type)",
    "std::__throw_system_error(int)",
])
def test_chibios_picolibc_rejects_libstdcxx_error_helpers(checker, monkeypatch, tmp_path, helper):
    waf, task = checker
    elf = tmp_path / "build" / "bin" / "firmware"
    elf.parent.mkdir(parents=True)
    map_path = tmp_path / "firmware.map"
    map_path.write_text("/build/modules/picolibc/libc.a(strtod.o)\n")
    task.inputs = [SimpleNamespace(abspath=lambda: str(elf))]
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "chibios"
    task.env.PICOLIBC_LIB = "/build/modules/picolibc/libc.a"
    task.env.PICOLIBC_MAP_PATH = str(map_path)
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.CHECK_SYMBOLS = False
    task.env.vehicle_binary = True
    task.env.SIM_ENABLED = False
    task.env.SYMBOLS_BLACKLIST = []
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T %s\n" % helper)
    with pytest.raises(waf.Errors.WafError, match="Disallowed symbol.*std::__throw_"):
        task.run()


def test_chibios_picolibc_allows_libstdcxx_error_helpers_in_sohw(checker, monkeypatch, tmp_path):
    waf, task = checker
    elf = tmp_path / "build" / "bin" / "firmware"
    elf.parent.mkdir(parents=True)
    map_path = tmp_path / "firmware.map"
    map_path.write_text("/build/modules/picolibc/libc.a(strtod.o)\n")
    task.inputs = [SimpleNamespace(abspath=lambda: str(elf))]
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "chibios"
    task.env.PICOLIBC_LIB = "/build/modules/picolibc/libc.a"
    task.env.PICOLIBC_MAP_PATH = str(map_path)
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.CHECK_SYMBOLS = False
    task.env.vehicle_binary = True
    task.env.SIM_ENABLED = True
    task.env.SYMBOLS_BLACKLIST = ["abort"]
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T std::__throw_bad_alloc()\n00002000 T abort\n")
    task.run()


def test_chibios_picolibc_allows_libstdcxx_error_helpers_in_examples(checker, monkeypatch, tmp_path):
    waf, task = checker
    elf = tmp_path / "build" / "examples" / "example"
    elf.parent.mkdir(parents=True)
    map_path = tmp_path / "example.map"
    map_path.write_text("/build/modules/picolibc/libc.a(strtod.o)\n")
    task.inputs = [SimpleNamespace(abspath=lambda: str(elf))]
    task.env.PICOLIBC = True
    task.env.PICOLIBC_MODE = "chibios"
    task.env.PICOLIBC_LIB = "/build/modules/picolibc/libc.a"
    task.env.PICOLIBC_MAP_PATH = str(map_path)
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.CHECK_SYMBOLS = False
    task.env.vehicle_binary = False
    task.env.SIM_ENABLED = False
    task.env.SYMBOLS_BLACKLIST = ["abort"]
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T std::__throw_bad_alloc()\n00002000 T abort\n")
    task.run()


def test_nonflight_vehicle_keeps_malloc_check(checker, monkeypatch):
    waf, task = checker
    task.env.ALLOW_NONFLIGHT_SYMBOLS = True
    task.env.LINKFLAGS = []
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T abort\n U malloc\n")
    with pytest.raises(waf.Errors.WafError, match="Missing malloc wrapping"):
        task.run()


@pytest.mark.parametrize("symbol", ["_malloc_r", "_malloc_r.constprop.0", "printf", "printf@@LIBC_1.0",
                                    "malloc", "calloc", "free", "read", "lseek", "write", "close", "fstat", "getenv",
                                    "__retarget_lock_init", "__retarget_lock_init_recursive",
                                    "__retarget_lock_close", "__retarget_lock_close_recursive",
                                    "__retarget_lock_acquire", "__retarget_lock_acquire_recursive",
                                    "__retarget_lock_try_acquire", "__retarget_lock_try_acquire_recursive",
                                    "__retarget_lock_release", "__retarget_lock_release_recursive"])
def test_unwrapped_symbol_rejected_without_cxx_checks(checker, monkeypatch, symbol):
    waf, task = checker
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = ["_malloc_r", "printf", "malloc", "calloc", "free",
                                  "read", "lseek", "write", "close", "fstat", "getenv",
                                  "__retarget_lock_init", "__retarget_lock_init_recursive",
                                  "__retarget_lock_close", "__retarget_lock_close_recursive",
                                  "__retarget_lock_acquire", "__retarget_lock_acquire_recursive",
                                  "__retarget_lock_try_acquire", "__retarget_lock_try_acquire_recursive",
                                  "__retarget_lock_release", "__retarget_lock_release_recursive"]
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "00001000 T %s\n" % symbol)
    with pytest.raises(waf.Errors.WafError, match="Disallowed unwrapped symbol"):
        task.run()


@pytest.mark.parametrize("kind", ["B", "D", "U", "W"])
def test_libc_mutex_rejected_without_cxx_checks(checker, monkeypatch, kind):
    waf, task = checker
    task.env.CHECK_SYMBOLS = False
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = ["__lock___libc_recursive_mutex"]
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 %s __lock___libc_recursive_mutex\n" % kind)
    with pytest.raises(waf.Errors.WafError, match="Disallowed unwrapped symbol.*__lock___libc_recursive_mutex"):
        task.run()


@pytest.mark.parametrize("kind", ["b", "d", "g", "r", "s"])
def test_local_data_is_not_a_libc_function(checker, monkeypatch, kind):
    waf, task = checker
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = ["time"]
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "00001000 %s time\n" % kind)
    task.run()


@pytest.mark.parametrize("entry", ["00001000 t time", "00001000 W time", " U time", " w time",
                                   "00001000 i time", "00001000 D time"])
@pytest.mark.parametrize("data_first", [False, True])
def test_local_data_cannot_hide_a_forbidden_symbol(checker, monkeypatch, entry, data_first):
    waf, task = checker
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = ["time"]
    entries = [entry, "00002000 b time"]
    if data_first:
        entries.reverse()
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "\n".join(entries) + "\n")
    with pytest.raises(waf.Errors.WafError, match="Disallowed unwrapped symbol.*time"):
        task.run()


def test_wrapper_names_are_not_blacklisted(checker, monkeypatch):
    waf, task = checker
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = ["_malloc_r", "printf", "getenv"]
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T __wrap__malloc_r\n00002000 T __wrap_printf\n00003000 T __wrap_getenv\n")
    task.run()


def test_existing_cxx_blacklist(checker, monkeypatch):
    waf, task = checker
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.CHECK_SYMBOLS = True
    task.env.SIM_ENABLED = False
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw:
                        "00001000 T operator new(unsigned long)\n")
    with pytest.raises(waf.Errors.WafError, match="Disallowed symbol"):
        task.run()
    task.env.SIM_ENABLED = True
    task.run()


@pytest.mark.parametrize("symbol, error", [
    ("operator new(unsigned int, std::align_val_t)", True),
    ("operator new[](unsigned long, std::align_val_t)", True),
    ("operator new(unsigned int, std::align_val_t, std::nothrow_t const&)", False),
    ("operator new[](unsigned long, std::align_val_t, std::nothrow_t const&)", False),
    ("operator delete(void*, std::align_val_t)", False),
])
def test_cxx_blacklist_aligned_new(checker, monkeypatch, symbol, error):
    waf, task = checker
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.CHECK_SYMBOLS = True
    monkeypatch.setattr(waf.subprocess, "check_output", lambda *a, **kw: "00001000 T %s\n" % symbol)
    if error:
        with pytest.raises(waf.Errors.WafError, match="Disallowed symbol.*align_val_t"):
            task.run()
    else:
        task.run()


def compile_fixture(tmp_path, source, flags):
    if sys.platform == "darwin":
        pytest.skip("these link fixtures require GNU --wrap support")
    cc = shutil.which("cc")
    if not cc or not shutil.which("nm"):
        pytest.skip("C compiler and nm required")
    src = tmp_path / "fixture.c"
    elf = tmp_path / "fixture"
    src.write_text(source)
    subprocess.run([cc, "-O0", "-fno-builtin", str(src), "-o", str(elf)] + flags, check=True)
    return elf


@pytest.mark.parametrize("lto", [[], ["-flto"]])
def test_linked_but_unused_wrapper_is_not_enough(checker, tmp_path, lto):
    waf, task = checker
    source = """
#include <stdlib.h>
void *__wrap_malloc(size_t size) { return calloc(1, size); }
int main(void) { void *p = malloc(4); free(p); return 0; }
"""
    elf = compile_fixture(tmp_path, source, lto)
    task.inputs = [SimpleNamespace(abspath=lambda: str(elf))]
    task.env.LINKFLAGS = []
    assert " __wrap_malloc\n" in subprocess.check_output(task.env.NM + [str(elf)], text=True)
    with pytest.raises(waf.Errors.WafError, match="Missing malloc wrapping"):
        task.run()
    compile_fixture(tmp_path, source, lto + ["-Wl,--wrap,malloc"])
    task.env.LINKFLAGS = ["-Wl,--wrap,malloc"]
    task.run()


def test_same_object_reference_bypasses_linker_wrap(checker, tmp_path):
    waf, task = checker
    elf = compile_fixture(tmp_path, """
int _malloc_r(void) { return 42; }
int main(void) { return _malloc_r() != 42; }
""", ["-Wl,--wrap,_malloc_r"])
    # No __wrap__malloc_r exists, yet the linker succeeds: the call was resolved
    # within its input object. The post-link blacklist must catch this.
    subprocess.run([str(elf)], check=True)
    task.inputs = [SimpleNamespace(abspath=lambda: str(elf))]
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = ["_malloc_r"]
    with pytest.raises(waf.Errors.WafError, match="Disallowed unwrapped symbol.*_malloc_r"):
        task.run()


def test_linked_local_data_is_not_blacklisted(checker, tmp_path):
    _, task = checker
    elf = compile_fixture(tmp_path, """
static unsigned time;
int main(void) { return time; }
""", [])
    task.inputs = [SimpleNamespace(abspath=lambda: str(elf))]
    task.env.CHECK_MALLOC_WRAPPING = False
    task.env.SYMBOLS_BLACKLIST = ["time"]
    task.run()


@pytest.mark.parametrize("policy, value, error", [
    ("SYMBOLS_BLACKLIST", ["_malloc_r"], "Disallowed unwrapped symbol"),
    ("CHECK_MALLOC_WRAPPING", False, None),
    ("CHECK_SYMBOLS", True, None),
    ("vehicle_binary", False, None),
    ("SIM_ENABLED", True, None),
    ("LINKFLAGS", [], "Missing malloc wrapping"),
    ("DEST_OS", "darwin", "Missing defined zero-filling malloc"),
    ("NM", [shutil.which("nm") or "nm", "--defined-only"], None),
])
def test_incremental_policy_change(tmp_path, policy, value, error):
    # Run real Waf builds against the same ELF, changing only the check policy.
    elf = compile_fixture(tmp_path, """
#include <stdlib.h>
void *__wrap_malloc(size_t size) { return calloc(1, size); }
int _malloc_r(void) { return 42; }
int main(void) { void *p = malloc(4); free(p); return _malloc_r() != 42; }
""", ["-Wl,--wrap,malloc"])
    original_elf = elf.read_bytes()
    root = Path(__file__).resolve().parents[3]
    (tmp_path / "wscript").write_text(f"""
import json
import sys
sys.path.insert(0, {str(root)!r})
from Tools.ardupilotwaf import ardupilotwaf

top = '.'
out = 'build'

def configure(cfg):
    pass

def build(bld):
    for key, value in json.loads(bld.path.find_node('policy.json').read()).items():
        bld.env[key] = value
    generator = bld(name='symbols')
    generator.create_task('check_elf_symbols', src=bld.path.find_node('fixture'))
""")
    settings = {
        "NM": [shutil.which("nm")],
        "vehicle_binary": True,
        "SIM_ENABLED": False,
        "CHECK_SYMBOLS": False,
        "CHECK_MALLOC_WRAPPING": True,
        "LINKFLAGS": ["-Wl,--wrap,malloc"],
        "DEST_OS": "linux",
        "SYMBOLS_BLACKLIST": [],
    }
    config = tmp_path / "policy.json"
    config.write_text(json.dumps(settings))

    def run_waf(command):
        return subprocess.run([sys.executable, str(root / "modules/waf/waf-light"), command],
                              cwd=tmp_path, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

    configured = run_waf("configure")
    assert configured.returncode == 0, configured.stdout
    first = run_waf("build")
    assert first.returncode == 0, first.stdout
    assert "checking symbols" in first.stdout
    unchanged = run_waf("build")
    assert unchanged.returncode == 0, unchanged.stdout
    assert "checking symbols" not in unchanged.stdout

    settings[policy] = value
    config.write_text(json.dumps(settings))
    changed = run_waf("build")
    assert "checking symbols" in changed.stdout
    if error:
        assert changed.returncode != 0, changed.stdout
        assert error in changed.stdout
    else:
        assert changed.returncode == 0, changed.stdout
    assert elf.read_bytes() == original_elf


def test_esp32_upload_waits_for_elf_check(checker):
    waf, _ = checker
    link, upload, check = (waf.Task.Task(env=waf.ConfigSet.ConfigSet()) for _ in range(3))
    link.outputs = ["ardupilot.elf"]
    gen = SimpleNamespace(
        env=SimpleNamespace(BOARD_CLASS="ESP32"), link_task=None, firmware_link_task=link, firmware_upload_task=upload,
        bld=SimpleNamespace(options=SimpleNamespace(upload_blueos=None)),
        create_task=lambda name, src: check)
    waf.post_link(gen)
    assert link in check.run_after
    assert check in upload.run_after
