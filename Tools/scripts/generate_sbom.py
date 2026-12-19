#!/usr/bin/env python3
'''
Generate an SPDX 3.0.1 Software Bill of Materials (SBOM) for one ChibiOS
firmware build.

The SBOM lists what was actually linked into the firmware, not what the
source tree contains. It reads the linker map that every ChibiOS link writes
(build/<board>/unpatched/<program>.map), keeps the objects that put at least
one byte into an allocated section, and assigns each of them to a component
by the path of its source file:

  - waf-built objects: compile_commands.json gives the source of each object
    and the object's .d file gives the headers it included
  - ChibiOS make objects: build/<board>/.dep/<object>.d gives the source
  - prebuilt and toolchain archives are components in their own right

The cross reference table of the map (ld --cref) gives the symbol references
between components; together with the headers each object included this is
the dependency graph of the components.

The output follows the SPDX 3.0.1 JSON-LD serialisation and the SPDX mapping
of BSI TR-03183-2 v2.1.0 (creator, timestamp, component creator, name,
version, filename, SHA-512 of deployable files, executable/archive/structured
properties, licences as SPDX expressions, dependency completeness).

Usage:
  Tools/scripts/generate_sbom.py --board CubeOrange --program arducopter \\
      --download-url-base https://firmware.ardupilot.org/Copter/latest/CubeOrange

With --strict any linked object that no component claims, any licence
header that contradicts the component it was assigned to, and any vendored
file with an unreviewed licence makes the script fail.

AP_FLAKE8_CLEAN
'''

import argparse
import ast
import datetime
import fnmatch
import hashlib
import json
import os
import platform
import re
import shlex
import struct
import subprocess
import sys
import uuid

from urllib.parse import quote
from urllib.parse import urlencode

SPDX_CONTEXT = "https://spdx.org/rdf/3.0.1/spdx-context.jsonld"
# named individuals, as the 3.0.1 JSON-LD context names them
SPDX_NONE_ELEMENT = "NoneElement"
SPDX_NOASSERTION_ELEMENT = "NoAssertionElement"
SPDX_NOASSERTION_LICENSE = "expandedlicensing_NoAssertionLicense"
TOOL_NAME = "generate_sbom.py"
# the generator is part of the ArduPilot tree, so its version is the
# version of the firmware it describes, with the commit pinned by its
# package URL
BSI_COMMENT = ("software_additionalPurpose is used to indicate the properties of BSI TR-03183-2: "
               "executable, archive, and container (structured) or firmware (unstructured).")

# files build_binaries.py publishes next to each other, with the BSI
# TR-03183-2 properties of each kind of file
RELEASE_FILE_KINDS = {
    # suffix: (media type, additional purposes, description)
    ".apj": ("application/json", ["archive", "container"],
             "firmware image, zlib compressed and base64 encoded in a JSON container"),
    ".abin": ("application/octet-stream", ["archive", "container"],
              "firmware image behind a text header with git version and MD5"),
    "_with_bl.hex": ("text/x-hex", ["archive", "container"],
                     "Intel HEX of bootloader and firmware"),
    ".hex": ("text/x-hex", ["archive", "container"], "Intel HEX of the firmware"),
    ".bin": ("application/octet-stream", ["executable", "archive", "firmware"],
             "raw firmware image"),
    ".elf": ("application/x-elf", ["executable", "archive", "container"],
             "firmware ELF with debug information"),
}
DEFAULT_RELEASE_SUFFIXES = [".apj", ".abin", "_with_bl.hex", ".hex"]

VEHICLE_DIRS = ["ArduCopter", "ArduPlane", "Rover", "ArduSub", "AntennaTracker", "Blimp",
                "Tools/AP_Periph", "Tools/AP_Bootloader"]

ARDUPILOT_ORG = "ArduPilot"

# ---------------------------------------------------------------------------
# Agents (component creators). BSI TR-03183-2 wants an email or URL for each.
AGENTS = {
    "ArduPilot": "https://ardupilot.org",
    "ChibiOS": "https://www.chibios.org",
    "ChaN": "http://elm-chan.org/fsw/ff/",
    "Arm": "https://www.arm.com",
    "STMicroelectronics": "https://github.com/STMicroelectronics",
    "picolibc": "https://github.com/picolibc/picolibc",
    "DroneCAN": "https://dronecan.github.io",
    "MAVLink": "https://mavlink.io",
    "Lua.org, PUC-Rio": "https://www.lua.org",
    "Sagetech": "https://sagetech.com",
    "Free Software Foundation": "https://gcc.gnu.org",
    "newlib": "https://sourceware.org/newlib/",
    "lwIP": "https://savannah.nongnu.org/projects/lwip/",
    "littlefs": "https://github.com/littlefs-project/littlefs",
    "eProsima": "https://github.com/eProsima",
    "Loup Vaillant": "https://monocypher.org",
    "Adam Green": "https://github.com/adamgreen",
    "Paul Sokolovsky": "https://github.com/pfalcon/uzlib",
    "Horizon Hobby": "https://github.com/SpektrumRC",
}

# ---------------------------------------------------------------------------
# Components. A linked object belongs to the first component whose prefix
# matches the path of its source file. Paths are relative to the source tree;
# files generated into the build directory start with "@build/" and absolute
# paths are outside both.
#
# version: a string, or (kind, argument) to read it from the source tree
# license: SPDX expression of the licence the creator distributes it under
#          (BSI "original licence", SPDX hasDeclaredLicense); the concluded
#          licence (BSI "distribution licence") is the same unless
#          "concluded" is given or the per-file scan computes it
# header_only: present when a linked object includes one of its headers
# header_check: regex every linked source file of the component must match
#               in its first lines, to catch a file assigned to the wrong
#               component

COMPONENTS = [
    dict(key="dronecan-generated",
         name="DroneCAN messages (generated C code)",
         prefixes=["@build/modules/DroneCAN/libcanard/dsdlc_generated/"],
         supplier="DroneCAN", purpose="library",
         version=("git", "modules/DroneCAN/DSDL"),
         repo=("https://github.com/DroneCAN/DSDL", "modules/DroneCAN/DSDL"),
         generator=("https://github.com/DroneCAN/dronecan_dsdlc", "modules/DroneCAN/dronecan_dsdlc"),
         copyright_files=[("modules/DroneCAN/DSDL/LICENSE", 5), ("modules/DroneCAN/dronecan_dsdlc/COPYING", 20)],
         license="MIT",
         comment=("C code generated at build time by dronecan_dsdlc from the DroneCAN DSDL message "
                  "definitions. The DSDL is MIT licensed and the generator's licence exception "
                  "places its output under the MIT licence.")),
    dict(key="mavlink-generated",
         name="MAVLink messages (generated C headers)",
         prefixes=["@build/libraries/GCS_MAVLink/include/mavlink/"],
         header_only=True,
         supplier="MAVLink", purpose="library",
         version=("git", "modules/mavlink"),
         repo=("https://github.com/ArduPilot/mavlink", "modules/mavlink"),
         license="MIT",
         per_file_license=True,
         copyright_files=[("modules/mavlink/pymavlink/COPYING", 20)],
         comment=("C headers generated at build time by pymavlink's mavgen from the MAVLink message "
                  "definitions. The generator is LGPL-3.0 licensed; its licence exception places "
                  "the generated output under the MIT licence. mavlink_sha256.h is Heimdal's "
                  "SHA-256 code under BSD-3-Clause.")),
    dict(key="ardupilot-generated",
         name=None,  # merged into the ArduPilot component
         prefixes=["@build/"],
         merge_into="ardupilot"),
    dict(key="fatfs",
         name="FatFs",
         prefixes=["modules/ChibiOS/ext/fatfs/",
                   "modules/ChibiOS/os/various/fatfs_bindings/fatfs_diskio.c"],
         supplier="ChaN", purpose="library",
         version=("regex", "modules/ChibiOS/ext/fatfs/source/ff.h", r"FatFs - Generic FAT Filesystem module\s+(R[0-9.a-z]+)"),
         repo=("https://github.com/ArduPilot/ChibiOS", "modules/ChibiOS"),
         homepage="http://elm-chan.org/fsw/ff/",
         license="LicenseRef-scancode-fatfs",
         comment=("Vendored in the ChibiOS tree (ext/fatfs, patched by ChibiOS). Includes the "
                  "ChibiOS disk I/O stub fatfs_diskio.c, which is derived from ChaN's skeleton.")),
    dict(key="chibios-rt",
         name="ChibiOS/RT",
         prefixes=["modules/ChibiOS/os/rt/", "modules/ChibiOS/os/oslib/",
                   "modules/ChibiOS/os/common/ports/", "modules/ChibiOS/os/license/"],
         supplier="ChibiOS", purpose="operatingSystem",
         version=("chibios", "CH_KERNEL"),
         repo=("https://github.com/ArduPilot/ChibiOS", "modules/ChibiOS"),
         homepage="https://www.chibios.org",
         license="GPL-3.0-only",
         header_check=r"GNU General Public License|version 3 of the License",
         comment=("RT kernel and OS library of ArduPilot's ChibiOS fork. ChibiOS/RT is "
                  "GPL-3.0 licensed; commercial licences are also offered by its author.")),
    dict(key="cmsis-core",
         name="CMSIS-Core(M)",
         prefixes=["modules/ChibiOS/os/common/ext/ARM/CMSIS/"],
         header_only=True,
         supplier="Arm", purpose="library",
         version=("cmsis-core", "modules/ChibiOS/os/common/ext/ARM/CMSIS/Core/Include/cmsis_version.h"),
         repo=("https://github.com/ArduPilot/ChibiOS", "modules/ChibiOS"),
         homepage="https://github.com/ARM-software/CMSIS_5",
         license="Apache-2.0",
         comment="Header-only Cortex-M core access layer, vendored in the ChibiOS tree."),
    dict(key="st-cmsis-device",
         name="STM32 CMSIS device headers",
         prefixes=["modules/ChibiOS/os/common/ext/ST/"],
         header_only=True,
         supplier="STMicroelectronics", purpose="library",
         version=("git", "modules/ChibiOS"),
         repo=("https://github.com/ArduPilot/ChibiOS", "modules/ChibiOS"),
         license="Apache-2.0",
         per_file_license=True,
         # the headers state their own licence, which differs by MCU family
         # (BSD-3-Clause for older families, Apache-2.0 for newer ones), so
         # the declared licence comes from the linked headers
         declared_from_files=True,
         comment="Header-only register definitions of the MCU family, vendored in the ChibiOS tree."),
    dict(key="chibios-hal",
         name="ChibiOS/HAL",
         prefixes=["modules/ChibiOS/"],
         supplier="ChibiOS", purpose="library",
         version=("chibios", "CH_HAL"),
         repo=("https://github.com/ArduPilot/ChibiOS", "modules/ChibiOS"),
         homepage="https://www.chibios.org",
         license="Apache-2.0",
         header_check=r"Apache License",
         comment="Hardware abstraction layer, startup code and support libraries of ArduPilot's ChibiOS fork."),
    dict(key="picolibc",
         name="picolibc",
         prefixes=["modules/picolibc/"],
         supplier="picolibc", purpose="library",
         version=("regex", "modules/picolibc/meson.build", r"version\s*:\s*'([0-9.]+)'"),
         repo=("https://github.com/ArduPilot/picolibc", "modules/picolibc"),
         homepage="https://github.com/picolibc/picolibc",
         license=None,  # computed from the linked files
         per_file_license=True,
         comment=("C library, built from source. The licence is computed from the files actually "
                  "linked: their SPDX-License-Identifier tags, otherwise COPYING.picolibc.")),
    dict(key="libcanard",
         name="libcanard",
         prefixes=["modules/DroneCAN/libcanard/"],
         supplier="DroneCAN", purpose="library",
         version=("git", "modules/DroneCAN/libcanard"),
         repo=("https://github.com/DroneCAN/libcanard", "modules/DroneCAN/libcanard"),
         license="MIT"),
    dict(key="lwip",
         name="lwIP",
         prefixes=["modules/lwip/"],
         supplier="lwIP", purpose="library",
         version=("regex", "modules/lwip/src/include/lwip/init.h",
                  r"LWIP_VERSION_MAJOR\s+(\d+).*?LWIP_VERSION_MINOR\s+(\d+).*?LWIP_VERSION_REVISION\s+(\d+)"),
         repo=("https://github.com/ArduPilot/lwip", "modules/lwip"),
         license="BSD-3-Clause"),
    dict(key="littlefs",
         name="littlefs",
         prefixes=["modules/littlefs/"],
         supplier="littlefs", purpose="library",
         version=("git", "modules/littlefs"),
         repo=("https://github.com/ArduPilot/littlefs", "modules/littlefs"),
         license="BSD-3-Clause"),
    dict(key="micro-xrce-dds-client",
         name="Micro XRCE-DDS Client",
         prefixes=["modules/Micro-XRCE-DDS-Client/"],
         supplier="eProsima", purpose="library",
         version=("git", "modules/Micro-XRCE-DDS-Client"),
         repo=("https://github.com/ardupilot/Micro-XRCE-DDS-Client", "modules/Micro-XRCE-DDS-Client"),
         license="Apache-2.0"),
    dict(key="micro-cdr",
         name="Micro-CDR",
         prefixes=["modules/Micro-CDR/"],
         supplier="eProsima", purpose="library",
         version=("git", "modules/Micro-CDR"),
         repo=("https://github.com/ardupilot/Micro-CDR", "modules/Micro-CDR"),
         license="Apache-2.0"),
    dict(key="lua",
         name="Lua",
         prefixes=["libraries/AP_Scripting/lua/"],
         repo=("https://github.com/ArduPilot/ardupilot", "."),
         supplier="Lua.org, PUC-Rio", purpose="library",
         version=("regex", "libraries/AP_Scripting/lua/src/lua.h",
                  r'LUA_VERSION_MAJOR\s+"(\d+)".*?LUA_VERSION_MINOR\s+"(\d+)".*?LUA_VERSION_RELEASE\s+"(\d+)"'),
         homepage="https://www.lua.org",
         copyright_files=[("libraries/AP_Scripting/lua/src/lua.h", 0)],
         license="MIT",
         comment="Vendored in the ArduPilot tree with ArduPilot changes."),
    dict(key="sagetech-sdk",
         name="Sagetech MXS SDK",
         prefixes=["libraries/AP_ADSB/sagetech-sdk/"],
         repo=("https://github.com/ArduPilot/ardupilot", "."),
         supplier="Sagetech", purpose="library",
         version=("git-path", "libraries/AP_ADSB/sagetech-sdk"),
         license="Apache-2.0",
         comment="Vendored in the ArduPilot tree."),
    dict(key="cmsis-dsp",
         name="CMSIS-DSP",
         prefixes=["libraries/AP_GyroFFT/CMSIS_5/"],
         repo=("https://github.com/ArduPilot/ardupilot", "."),
         supplier="Arm", purpose="library",
         version=("regex", "libraries/AP_GyroFFT/CMSIS_5/include/arm_math.h", r"@version\s+V([0-9.]+)"),
         copyright_files=[("libraries/AP_GyroFFT/CMSIS_5/include/arm_math.h", 20)],
         homepage="https://github.com/ARM-software/CMSIS_5",
         license="Apache-2.0",
         prebuilt=True,
         comment="Prebuilt library from CMSIS 5.6.0, vendored in the ArduPilot tree."),
    dict(key="monocypher",
         name="Monocypher",
         prefixes=["libraries/AP_CheckFirmware/monocypher."],
         repo=("https://github.com/ArduPilot/ardupilot", "."),
         supplier="Loup Vaillant", purpose="library",
         version=("regex", "libraries/AP_CheckFirmware/monocypher.h", r"Monocypher version ([0-9.]+)"),
         homepage="https://monocypher.org",
         license="BSD-2-Clause OR CC0-1.0",
         comment="Vendored in the ArduPilot tree."),
    dict(key="uzlib",
         name="uzlib",
         prefixes=["libraries/AP_ROMFS/tinf"],
         repo=("https://github.com/ArduPilot/ardupilot", "."),
         supplier="Paul Sokolovsky", purpose="library",
         version=("git-path", "libraries/AP_ROMFS/tinflate.cpp"),
         homepage="https://github.com/pfalcon/uzlib",
         license="Zlib",
         header_check=r"provided 'as-is'|uzlib",
         comment="Inflate library (uzlib, based on Joergen Ibsen's tinf), vendored in the ArduPilot tree."),
    dict(key="crashcatcher",
         name="CrashCatcher",
         prefixes=["libraries/AP_HAL_ChibiOS/CrashCatcher.",
                   "libraries/AP_HAL_ChibiOS/hwdef/common/CrashCatcher"],
         repo=("https://github.com/ArduPilot/ardupilot", "."),
         supplier="Adam Green", purpose="library",
         version=("git-path", "libraries/AP_HAL_ChibiOS/CrashCatcher.cpp"),
         homepage="https://github.com/adamgreen/CrashCatcher",
         license="Apache-2.0",
         header_check=r"Apache License",
         comment="Hard fault handler, vendored in the ArduPilot tree with ArduPilot changes."),
    dict(key="srxl2",
         name="Spektrum SRXL2 library",
         prefixes=["libraries/AP_RCProtocol/spm_srxl"],
         repo=("https://github.com/ArduPilot/ardupilot", "."),
         supplier="Horizon Hobby", purpose="library",
         version=("git-path", "libraries/AP_RCProtocol/spm_srxl.cpp"),
         homepage="https://github.com/SpektrumRC/SRXL2",
         license="MIT",
         header_check=r"MIT License",
         comment="Vendored in the ArduPilot tree."),
    dict(key="ardupilot",
         name="ArduPilot",
         prefixes=["libraries/", "Tools/", "ArduCopter/", "ArduPlane/", "Rover/", "ArduSub/",
                   "AntennaTracker/", "Blimp/"],
         supplier="ArduPilot", purpose="application",
         version=("vehicle", None),
         repo=("https://github.com/ArduPilot/ardupilot", "."),
         homepage="https://ardupilot.org",
         license="GPL-3.0-or-later",
         per_file_license=True,
         comment=("ArduPilot's own code, including ArduPilot code compiled into the ChibiOS library "
                  "and code generated at build time.")),
]

# Toolchain archives, by file name. Their sources are not available, so they
# are listed with the archive's hash.
TOOLCHAIN_LIBS = [
    dict(key="libgcc", match=r"^libgcc\.a$", name="libgcc", supplier="Free Software Foundation",
         version="gcc", license="GPL-3.0-or-later WITH GCC-exception-3.1",
         comment="GCC low-level runtime library from the toolchain."),
    dict(key="libstdcxx", match=r"^libstdc\+\+.*\.a$|^libsupc\+\+.*\.a$", name="libstdc++",
         supplier="Free Software Foundation", version="gcc",
         license="GPL-3.0-or-later WITH GCC-exception-3.1",
         comment="GNU C++ runtime library from the toolchain."),
    dict(key="newlib-libm", match=r"^libm\.a$", name="newlib libm", supplier="newlib",
         version="newlib", license=None, per_file_license=True,
         comment=("Maths library of the toolchain's newlib. newlib is not GPL: it is a collection of "
                  "files under permissive licences (COPYING.NEWLIB). The licence is computed from the "
                  "linked members: fdlibm files (SunPro), Arm optimized routines (BSD-3-Clause) and "
                  "Red Hat/Cygnus files.")),
    dict(key="newlib-libc", match=r"^libc(_nano)?\.a$|^libg(_nano)?\.a$", name="newlib libc",
         supplier="newlib", version="newlib", license="LicenseRef-ArduPilot-newlib",
         comment="C library of the toolchain's newlib."),
    dict(key="libnosys", match=r"^libnosys\.a$", name="libnosys", supplier="newlib",
         version="newlib", license="LicenseRef-ArduPilot-newlib", comment="newlib system call stubs."),
]

# Identifiers of each package: package URLs (the first is the package's
# software_packageUrl) and CPEs. {commit} is the commit of the component's
# repository, {ardupilot} the ArduPilot commit and {version} its version.
# Code vendored inside another repository also gets a package URL with the
# subpath it is kept at.
PACKAGE_IDS = {
    "dronecan-generated": ["pkg:github/DroneCAN/DSDL@{commit}"],
    "mavlink-generated": ["pkg:github/ArduPilot/mavlink@{commit}"],
    "fatfs": ["pkg:generic/fatfs@{version}", "pkg:github/ArduPilot/ChibiOS@{commit}#ext/fatfs"],
    "chibios-rt": ["pkg:github/ArduPilot/ChibiOS@{commit}#os/rt", "pkg:generic/chibios-rt@{version}"],
    "cmsis-core": ["pkg:generic/cmsis-core@{version}",
                   "pkg:github/ArduPilot/ChibiOS@{commit}#os/common/ext/ARM/CMSIS"],
    "st-cmsis-device": ["pkg:github/ArduPilot/ChibiOS@{commit}#os/common/ext/ST"],
    "chibios-hal": ["pkg:github/ArduPilot/ChibiOS@{commit}#os/hal", "pkg:generic/chibios-hal@{version}"],
    "picolibc": ["pkg:github/ArduPilot/picolibc@{commit}", "pkg:generic/picolibc@{version}"],
    "libcanard": ["pkg:github/DroneCAN/libcanard@{commit}"],
    "lwip": ["pkg:github/ArduPilot/lwip@{commit}", "pkg:generic/lwip@{version}"],
    "littlefs": ["pkg:github/ArduPilot/littlefs@{commit}"],
    "micro-xrce-dds-client": ["pkg:github/ardupilot/Micro-XRCE-DDS-Client@{commit}"],
    "micro-cdr": ["pkg:github/ardupilot/Micro-CDR@{commit}"],
    "lua": ["pkg:generic/lua@{version}", "pkg:github/ArduPilot/ardupilot@{commit}#libraries/AP_Scripting/lua",
            "cpe:2.3:a:lua:lua:{version}:*:*:*:*:*:*:*"],
    "sagetech-sdk": ["pkg:github/ArduPilot/ardupilot@{commit}#libraries/AP_ADSB/sagetech-sdk"],
    "cmsis-dsp": ["pkg:github/ARM-software/CMSIS_5@5.6.0",
                  "pkg:github/ArduPilot/ardupilot@{commit}#libraries/AP_GyroFFT/CMSIS_5"],
    "monocypher": ["pkg:github/LoupVaillant/Monocypher@{version}",
                   "pkg:github/ArduPilot/ardupilot@{commit}#libraries/AP_CheckFirmware"],
    "uzlib": ["pkg:github/ArduPilot/ardupilot@{commit}#libraries/AP_ROMFS/tinflate.cpp"],
    "crashcatcher": ["pkg:github/ArduPilot/ardupilot@{commit}#libraries/AP_HAL_ChibiOS/CrashCatcher.cpp"],
    "srxl2": ["pkg:github/ArduPilot/ardupilot@{commit}#libraries/AP_RCProtocol/spm_srxl.cpp"],
    "ardupilot": ["pkg:github/ArduPilot/ardupilot@{commit}"],
    "libgcc": ["pkg:generic/gcc@{version}#libgcc", "cpe:2.3:a:gnu:gcc:{version}:*:*:*:*:*:*:*"],
    "libstdcxx": ["pkg:generic/gcc@{version}#libstdc%2B%2B-v3", "cpe:2.3:a:gnu:gcc:{version}:*:*:*:*:*:*:*"],
    "newlib-libm": ["pkg:generic/newlib@{version}#newlib/libm"],
    "newlib-libc": ["pkg:generic/newlib@{version}#newlib/libc"],
    "libnosys": ["pkg:generic/newlib@{version}#libgloss"],
    "compiler": ["pkg:generic/gcc@{version}", "cpe:2.3:a:gnu:gcc:{version}:*:*:*:*:*:*:*"],
}

# Toolchain distributions recognised by the compiler's --version line. The
# STM32 releases use Arm's own toolchain, unmodified, which ArduPilot
# re-shares from its server; Arm is then the supplier of the compiler and of
# the runtime libraries linked from it (whose creators stay GCC and newlib).
TOOLCHAIN_DISTRIBUTIONS = [
    dict(match=r"GNU Arm Embedded Toolchain ([^\s)]+)",
         name="GNU Arm Embedded Toolchain {release}",
         supplier="Arm",
         download="https://firmware.ardupilot.org/Tools/STM32-tools/gcc-arm-none-eabi-{release}-{arch}-linux.tar.bz2",
         upstream="https://developer.arm.com/downloads/-/gnu-rm",
         comment=("Arm's GNU Arm Embedded Toolchain {release}, unmodified, as re-shared by ArduPilot at "
                  "{download}; the original is published by Arm at {upstream}.")),
    dict(match=r"Arm GNU Toolchain ([^\s)]+)",
         name="Arm GNU Toolchain {release}",
         supplier="Arm",
         download="NOASSERTION",
         upstream="https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads",
         comment="Arm GNU Toolchain {release}, published by Arm at {upstream}."),
]

LICENSE_REFS = {
    # LicenseRef id: URI of the licence text
    # ChaN's licence; the author calls it equivalent to BSD-1-Clause, but its
    # text does not match the SPDX BSD-1-Clause text, so BSI's next step,
    # the ScanCode identifier, applies
    "LicenseRef-scancode-fatfs": "https://scancode-licensedb.aboutcode.org/fatfs.html",
    "LicenseRef-scancode-public-domain": "https://scancode-licensedb.aboutcode.org/public-domain.html",
    # Red Hat / Cygnus files of newlib: COPYING.NEWLIB item (1), or the short
    # Red Hat permission notice some files carry
    "LicenseRef-ArduPilot-newlib-redhat": "https://sourceware.org/git/?p=newlib-cygwin.git;a=blob;f=COPYING.NEWLIB",
    "LicenseRef-ArduPilot-newlib": "https://sourceware.org/git/?p=newlib-cygwin.git;a=blob;f=COPYING.NEWLIB",
}

# Files inside the ArduPilot tree whose licence is not ArduPilot's
# GPL-3.0-or-later. Every linked ArduPilot file (or header it includes)
# whose header names another licence must be listed here, so that code
# taken from elsewhere is reviewed once. Whole third-party libraries are
# components of their own instead (see COMPONENTS).
# path: SPDX expression of every notice in the file, as reviewed
ARDUPILOT_FILE_LICENSES = {
    # avr-libc
    "libraries/AP_HAL/utility/ftoa_engine.cpp": "BSD-3-Clause",
    "libraries/AP_HAL/utility/ftoa_engine.h": "BSD-3-Clause",
    "libraries/AP_HAL/utility/print_vprintf.cpp": "BSD-3-Clause",
    "libraries/AP_HAL/utility/utoa_invert.cpp": "BSD-3-Clause",
    "libraries/AP_HAL/utility/xtoa_fast.h": "BSD-3-Clause",
    # PX4
    "libraries/AP_HAL/utility/dsm.cpp": "BSD-3-Clause",
    "libraries/AP_RCProtocol/AP_RCProtocol_ST24.cpp": "BSD-3-Clause",
    "libraries/AP_RCProtocol/AP_RCProtocol_SUMD.cpp": "BSD-3-Clause",
    "libraries/AP_RCProtocol/AP_RCProtocol_SBUS.cpp": "GPL-3.0-or-later AND BSD-3-Clause",
    "libraries/AP_SBusOut/AP_SBusOut.cpp": "BSD-3-Clause",
    "libraries/AP_IOMCU/fw_uploader.cpp": "GPL-3.0-or-later AND BSD-3-Clause",
    "libraries/AP_HAL_Linux/Flow_PX4.cpp": "BSD-3-Clause",
    # NuttX
    "libraries/AP_HAL_ChibiOS/hwdef/common/flash.c": "GPL-3.0-or-later AND BSD-3-Clause",
    # ChibiOS demo and configuration files (stubs.c also carries newlib's syscalls notice, via Michael Fischer)
    "libraries/AP_HAL_ChibiOS/hwdef/common/stm32f1_mcuconf.h": "Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/stm32f3_mcuconf.h": "Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/stm32f47_mcuconf.h": "GPL-3.0-or-later AND Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/stm32g4_mcuconf.h": "Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/stm32h7_A3_mcuconf.h": "Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/stm32h7_mcuconf.h": "Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/stm32h7_type2_mcuconf.h": "Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/stm32l4+_mcuconf.h": "Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/stm32l4_mcuconf.h": "Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/halconf.h": "GPL-3.0-or-later AND Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/mcuconf.h": "GPL-3.0-or-later AND Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/usbcfg.c": "GPL-3.0-or-later AND Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/usbcfg.h": "GPL-3.0-or-later AND Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/usbcfg_common.c": "GPL-3.0-or-later AND Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/usbcfg_dualcdc.c": "GPL-3.0-or-later AND Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/stubs.c": "GPL-3.0-or-later AND Apache-2.0 AND BSD-3-Clause",
    # Bob Anderson's sysperf
    "libraries/AP_HAL_ChibiOS/hwdef/common/sysperf.c": "Apache-2.0",
    "libraries/AP_HAL_ChibiOS/hwdef/common/sysperf.h": "Apache-2.0",
    # UAVCAN CAN drivers (Pavel Kirienko)
    "libraries/AP_HAL_ChibiOS/CANFDIface.cpp": "GPL-3.0-or-later AND MIT",
    "libraries/AP_HAL_ChibiOS/CANFDIface.h": "GPL-3.0-or-later AND MIT",
    "libraries/AP_HAL_ChibiOS/CANIface.h": "GPL-3.0-or-later AND MIT",
    "libraries/AP_HAL_ChibiOS/CanIface.cpp": "GPL-3.0-or-later AND MIT",
    "libraries/AP_HAL_ChibiOS/bxcan.hpp": "GPL-3.0-or-later AND MIT",
    # Bosch Sensortec device microcode
    "libraries/AP_InertialSensor/AP_InertialSensor_BMI270.cpp": "GPL-3.0-or-later AND BSD-3-Clause",
    # ROBOTIS dynamixel_sdk
    "libraries/AP_RobotisServo/AP_RobotisServo.cpp": "GPL-3.0-or-later AND Apache-2.0",
    # FreeBSD
    "libraries/AP_Common/missing/fenv.h": "BSD-2-Clause",
    # ccache / NetBSD getopt
    "libraries/AP_HAL/utility/getopt_cpp.cpp": "BSD-3-Clause",
    # systemd
    "libraries/AP_HAL/utility/sparse-endian.h": "MIT",
    # picojson
    "libraries/AP_JSON/AP_JSON.cpp": "BSD-2-Clause",
    # lwIP
    "libraries/AP_Networking/config/lwipopts.h": "BSD-3-Clause",
    # Horizon Hobby, released to the public domain
    "libraries/AP_RCTelemetry/spektrumTelemetrySensors.h": "LicenseRef-scancode-public-domain",
    # gSOAP
    "libraries/AP_ONVIF/soap/onvif.h": "GPL-2.0-or-later",
    # contributors who chose GPL-2.0-or-later
    "libraries/AP_Compass/AP_Compass_IST8308.cpp": "GPL-2.0-or-later",
    "libraries/AP_Compass/AP_Compass_IST8308.h": "GPL-2.0-or-later",
}

# picolibc: licence names of COPYING.picolibc whose text matches exactly one
# SPDX licence. Made with a helper that compares each text with the SPDX
# licence list templates; names that are not here become
# LicenseRef-ArduPilot-picolibc-<name>.
PICOLIBC_LICENSE_MAP = {
    "BSD2-1": "BSD-2-Clause", "BSD2-2": "BSD-2-Clause", "BSD2-3": "BSD-2-Clause", "BSD2-4": "BSD-2-Clause",
    "BSD2-5": "BSD-2-Clause", "BSD2-7": "BSD-2-Clause", "BSD2-8": "BSD-2-Clause", "BSD2-9": "BSD-2-Clause",
    "BSD2-10": "BSD-2-Clause", "BSD2-12": "BSD-2-Clause", "BSD3-1": "BSD-3-Clause", "BSD3-2": "BSD-3-Clause",
    "BSD3-3": "BSD-3-Clause", "BSD3-4": "BSD-3-Clause", "BSD3-5": "BSD-3-Clause", "BSD3-6": "BSD-3-Clause",
    "BSD3-7": "BSD-3-Clause", "BSD3-8": "BSD-3-Clause", "BSD3-9": "BSD-3-Clause-Clear",
    "BSD3-10": "BSD-3-Clause", "BSD3-11": "BSD-3-Clause", "BSD3-12": "BSD-3-Clause",
    "BSD3-13": "BSD-3-Clause", "BSD3-14": "BSD-3-Clause", "BSD3-15": "BSD-3-Clause",
    "BSD3-16": "BSD-3-Clause", "BSD3-18": "BSD-3-Clause", "BSD3-19": "BSD-3-Clause",
    "BSD3-20": "BSD-3-Clause", "BSD3-21": "BSD-3-Clause", "BSD3-22": "BSD-3-Clause",
    "BSD3-23": "BSD-3-Clause", "BSD3-24": "BSD-3-Clause", "BSD3-25": "BSD-3-Clause",
    "BSD3-26": "BSD-3-Clause", "BSD3-27": "BSD-3-Clause", "BSD3-28": "BSD-3-Clause",
    "BSD3-29": "BSD-3-Clause", "BSD3-30": "BSD-3-Clause", "BSD3-31": "BSD-3-Clause",
    "BSD3-32": "BSD-3-Clause", "BSD3-33": "BSD-3-Clause", "BSD3-35": "BSD-3-Clause",
    "BSD3-37": "BSD-3-Clause-Clear", "Default-1": "BSD-3-Clause", "Other-5": "OAR", "Other-9": "HP-1986",
    "Other-15": "HPND-merchantability-variant", "Other-20": "Martin-Birgmeier", "Other-21": "SMLNJ",
    "Other-24": "SunPro", "Other-25": "SunPro", "Other-26": "SunPro", "Other-27": "SunPro",
}


# newlib libm: the licence of each source file (by its name without .c) in
# newlib/libm/math and newlib/libm/common, the same in newlib 3.3.0 (Arm's
# 10-2020-q4 toolchain) and 4.4.0. Read from the file headers: "Developed at
# SunPro" = SunPro, SPDX tags as written, IBM's long double files =
# BSD-3-Clause, musl's nexttowardf = MIT, Red Hat / Cygnus notices and files
# with no header (COPYING.NEWLIB item 1) = LicenseRef-ArduPilot-newlib-redhat.
NEWLIB_LIBM_LICENSES = {
    "SunPro": (
        "e_acos e_acosh e_asin e_atan2 e_atanh e_cosh e_exp e_fmod e_hypot e_j0 e_j1 e_jn e_log e_log10 e_pow "
        "e_rem_pio2 e_remainder e_scalb e_sinh e_sqrt e_tgamma ef_acos ef_acosh ef_asin ef_atan2 ef_atanh "
        "ef_cosh ef_exp ef_fmod ef_hypot ef_j0 ef_j1 ef_jn ef_log ef_log10 ef_pow ef_rem_pio2 ef_remainder "
        "ef_scalb ef_sinh ef_sqrt ef_tgamma er_gamma er_lgamma erf_gamma erf_lgamma k_cos k_rem_pio2 k_sin "
        "k_standard k_tan kf_cos kf_rem_pio2 kf_sin kf_tan s_asinh s_atan s_cbrt s_ceil s_copysign s_cos "
        "s_erf s_exp10 s_expm1 s_fabs s_finite s_floor s_frexp s_ilogb s_isnan s_isnand s_ldexp s_lib_ver "
        "s_llrint s_llround s_log1p s_log2 s_logb s_lrint s_lround s_modf s_nearbyint s_nextafter s_pow10 "
        "s_remquo s_rint s_round s_scalbln s_scalbn s_signif s_sin s_tan s_tanh s_trunc sf_asinh sf_atan "
        "sf_cbrt sf_ceil sf_copysign sf_cos sf_erf sf_exp10 sf_expm1 sf_fabs sf_finite sf_floor sf_frexp "
        "sf_ilogb sf_isnan sf_isnanf sf_ldexp sf_llrint sf_llround sf_log1p sf_logb sf_lrint sf_lround "
        "sf_modf sf_nearbyint sf_nextafter sf_pow10 sf_remquo sf_rint sf_round sf_scalbln sf_scalbn sf_signif "
        "sf_sin sf_tan sf_tanh sf_trunc w_acos w_acosh w_asin w_atan2 w_atanh w_cosh w_exp w_exp2 w_fmod "
        "w_gamma w_hypot w_j0 w_j1 w_jn w_lgamma w_log w_log10 w_pow w_remainder w_scalb w_sinh w_sqrt "
        "w_tgamma wf_acos wf_acosh wf_asin wf_atan2 wf_atanh wf_cosh wf_exp wf_exp2 wf_fmod wf_gamma wf_hypot "
        "wf_j0 wf_j1 wf_jn wf_lgamma wf_log wf_log10 wf_log2 wf_pow wf_remainder wf_scalb wf_sinh wf_sqrt "
        "wf_tgamma wr_gamma wr_lgamma wrf_gamma wrf_lgamma"),
    "BSD-3-Clause": (
        "acoshl acosl asinhl asinl atan2l atanhl atanl cbrtl ceill copysignl cosf coshl cosl erfcl erfl exp "
        "exp2 exp2l exp_data expl expm1l fabsl fdiml floorl fmal fmaxl fminl fmodl frexpl hypotl ilogbl "
        "ldexpl lgammal llrintl llroundl log log10l log1pl log2 log2_data log2l log_data logbl logl lrintl "
        "lroundl math_err math_errf modfl nanl nearbyintl nextafterl nexttoward nexttowardl pow pow_log_data "
        "powl remainderl remquol rintl roundl scalblnl scalbnl sf_exp sf_exp2 sf_exp2_data sf_log sf_log2 "
        "sf_log2_data sf_log_data sf_pow sf_pow_log2_data sincosf sincosf_data sinf sinhl sinl sqrtl tanhl "
        "tanl tgammal truncl"),
    "LicenseRef-ArduPilot-newlib-redhat": (
        "el_hypot isgreater s_fdim s_fma s_fmax s_fmin s_fpclassify s_infinity s_isinf s_isinfd s_nan "
        "s_signbit sf_fdim sf_fma sf_fmax sf_fmin sf_fpclassify sf_infinity sf_isinf sf_isinff sf_nan signgam "
        "sl_finite w_drem w_sincos wf_drem wf_sincos"),
    "MIT": (
        "nexttowardf"),
}


# newlib libm: the copyright statements of each source file, read from the
# same newlib releases. Files with no statement of their own are Red Hat's,
# under COPYING.NEWLIB item (1), whose statement is used for them.
NEWLIB_LIBM_COPYRIGHTS = {
    "Copyright \u00a9 2005-2014 Rich Felker, et al.": "nexttowardf",
    "Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.": (
        "e_acos e_acosh e_asin e_atan2 e_atanh e_cosh e_exp e_fmod e_hypot e_j0 e_j1 e_jn e_log e_log10 e_pow "
        "e_rem_pio2 e_remainder e_scalb e_sinh e_sqrt e_tgamma ef_acos ef_acosh ef_asin ef_atan2 ef_atanh "
        "ef_cosh ef_exp ef_fmod ef_hypot ef_j0 ef_j1 ef_jn ef_log ef_log10 ef_pow ef_rem_pio2 ef_remainder "
        "ef_scalb ef_sinh ef_sqrt ef_tgamma er_gamma er_lgamma erf_gamma erf_lgamma k_cos k_rem_pio2 k_sin "
        "k_standard k_tan kf_cos kf_rem_pio2 kf_sin kf_tan s_asinh s_atan s_cbrt s_ceil s_copysign s_cos "
        "s_erf s_exp10 s_expm1 s_fabs s_finite s_floor s_frexp s_ilogb s_isnan s_isnand s_ldexp s_lib_ver "
        "s_llrint s_llround s_log1p s_log2 s_logb s_lrint s_lround s_modf s_nearbyint s_nextafter s_pow10 "
        "s_remquo s_rint s_round s_scalbln s_scalbn s_signif s_sin s_tan s_tanh s_trunc sf_asinh sf_atan "
        "sf_cbrt sf_ceil sf_copysign sf_cos sf_erf sf_exp10 sf_expm1 sf_fabs sf_finite sf_floor sf_frexp "
        "sf_ilogb sf_isnan sf_isnanf sf_ldexp sf_llrint sf_llround sf_log1p sf_logb sf_lrint sf_lround "
        "sf_modf sf_nearbyint sf_nextafter sf_pow10 sf_remquo sf_rint sf_round sf_scalbln sf_scalbn sf_signif "
        "sf_sin sf_tan sf_tanh sf_trunc w_acos w_acosh w_asin w_atan2 w_atanh w_cosh w_exp w_exp2 w_fmod "
        "w_gamma w_hypot w_j0 w_j1 w_jn w_lgamma w_log w_log10 w_pow w_remainder w_scalb w_sinh w_sqrt "
        "w_tgamma wf_acos wf_acosh wf_asin wf_atan2 wf_atanh wf_cosh wf_exp wf_exp2 wf_fmod wf_gamma wf_hypot "
        "wf_j0 wf_j1 wf_jn wf_lgamma wf_log wf_log10 wf_log2 wf_pow wf_remainder wf_scalb wf_sinh wf_sqrt "
        "wf_tgamma wr_gamma wr_lgamma wrf_gamma wrf_lgamma"),
    "(C) Copyright IBM Corp. 2009": (
        "acoshl acosl asinhl asinl atan2l atanhl atanl cbrtl ceill copysignl coshl cosl erfcl erfl exp2l expl "
        "expm1l fabsl fdiml floorl fmal fmaxl fminl fmodl frexpl hypotl ilogbl ldexpl lgammal llrintl "
        "llroundl log10l log1pl logl lrintl lroundl modfl nanl nearbyintl nextafterl powl remainderl remquol "
        "rintl roundl scalblnl scalbnl sinhl sinl sqrtl tanhl tanl tgammal truncl"),
    "Copyright (c) 1994-2009 Red Hat, Inc. All rights reserved.": (
        "isgreater s_fma s_infinity s_isinf s_isinfd s_nan sf_infinity sf_isinf sf_isinff sf_nan signgam "
        "w_drem w_sincos wf_drem wf_sincos"),
    "Copyright (c) 2018 Arm Ltd. All rights reserved.": (
        "cosf exp exp2 exp_data log log2 log2_data log_data math_err pow pow_log_data sincosf sincosf_data "
        "sinf"),
    "Copyright (C) 2002 by Red Hat, Incorporated. All rights reserved.": (
        "s_fdim s_fmax s_fmin s_signbit sf_fdim sf_fma sf_fmax sf_fmin"),
    "Copyright (c) 2017 Arm Ltd. All rights reserved.": (
        "sf_exp sf_exp2 sf_exp2_data sf_log sf_log2 sf_log2_data sf_log_data sf_pow_log2_data"),
    "Copyright (c) 2014 Mentor Graphics, Inc.": (
        "log2l logbl nexttoward nexttowardl"),
    "Copyright (C) 2015 by Red Hat, Incorporated. All rights reserved.": (
        "el_hypot sl_finite"),
    "Copyright (c) 2017-2018 Arm Ltd. All rights reserved.": (
        "math_errf sf_pow"),
    "Copyright (C) 2002, 2007 by Red Hat, Incorporated. All rights reserved.": (
        "s_fpclassify"),
    "Copyright (C) 2002,2007 by Red Hat, Incorporated. All rights reserved.": (
        "sf_fpclassify"),
    "Copyright (c) 2007 Steven G. Kargl": (
        "sqrtl"),
}


class SbomError(Exception):
    pass


def warn(msg):
    print("generate_sbom: warning: %s" % msg, file=sys.stderr)


def sha(path, algorithm):
    h = hashlib.new(algorithm)
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def git_blob_id(path):
    '''the id git gives the file's contents, as a gitoid'''
    with open(path, 'rb') as f:
        data = f.read()
    h = hashlib.sha1(b"blob %u\0" % len(data))
    h.update(data)
    return h.hexdigest()


def run_git(srcroot, args):
    try:
        out = subprocess.run(["git", "-C", srcroot] + args, check=True,
                             capture_output=True, text=True).stdout
    except (subprocess.CalledProcessError, FileNotFoundError):
        return None
    return out.strip()


# ---------------------------------------------------------------------------
# linker map

OBJ_TOKEN = re.compile(r'(\S+\.a\([^()\s]+\)|\S+\.o(?:bj)?)$')
INPUT_LINE = re.compile(r'^ (?:(\S+)\s+|\s+)0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s+(\S+(?:\([^()]*\))?)\s*$')
NON_ALLOC = re.compile(r'^\.(debug|comment|ARM\.attributes|stab|note|gnu_debug|symtab|strtab|shstrtab)')


class LinkerMap:
    '''what a GNU ld map with --cref says about the link'''

    def __init__(self, path):
        self.path = path
        self.loaded = []            # LOAD lines: object files and archives
        self.members = {}           # archive(member) -> referenced from
        self.bytes = {}             # input -> bytes in allocated sections
        self.sections = {}          # input -> set of input section names with bytes
        self.defines = {}           # symbol -> defining input
        self.references = []        # (referencing input, defining input)
        self._parse()

    def _parse(self):
        with open(self.path, 'r', errors='replace') as f:
            lines = f.read().split('\n')
        part = "members"
        current_member = None
        output_section = None
        pending_input = None
        cref_symbol = None
        cref_definer = None
        for line in lines:
            if line.startswith("Discarded input sections") or line.startswith("Allocating common symbols"):
                part = "skip"
                continue
            if line.startswith("Memory Configuration"):
                part = "skip"
                continue
            if line.startswith("Linker script and memory map"):
                part = "memory"
                continue
            if line.startswith("Cross Reference Table"):
                part = "cref"
                continue
            if part == "members":
                if line and not line[0].isspace():
                    current_member = line.strip()
                    self.members.setdefault(current_member, [])
                elif line.strip() and current_member is not None:
                    self.members[current_member].append(line.strip())
            elif part == "memory":
                if line.startswith("LOAD "):
                    self.loaded.append(line[5:].strip())
                    continue
                if line.startswith("OUTPUT("):
                    part = "skip"
                    continue
                if line and not line[0].isspace():
                    output_section = line.split()[0]
                    pending_input = None
                    continue
                if output_section is None or NON_ALLOC.match(output_section) or output_section == "/DISCARD/":
                    continue
                m = INPUT_LINE.match(line)
                if m:
                    secname = m.group(1) or pending_input
                    size = int(m.group(3), 16)
                    obj = m.group(4)
                    pending_input = None
                    if secname is None or secname.startswith('*') or not OBJ_TOKEN.match(obj):
                        continue
                    if size:
                        self.bytes[obj] = self.bytes.get(obj, 0) + size
                        self.sections.setdefault(obj, set()).add(secname)
                    continue
                stripped = line.strip()
                if line.startswith(" ") and not line.startswith("  ") and len(stripped.split()) == 1 \
                   and not stripped.startswith('*') and not stripped.startswith('0x'):
                    # a long input section name, its address, size and file follow on the next line
                    pending_input = stripped
            elif part == "cref":
                if not line.strip() or line.startswith("Symbol "):
                    continue
                if not line[0].isspace():
                    m = OBJ_TOKEN.search(line)
                    if m and line[:m.start()].strip():
                        cref_symbol = line[:m.start()].strip()
                        cref_definer = m.group(1)
                        self.defines.setdefault(cref_symbol, cref_definer)
                    else:
                        cref_symbol = line.strip()
                        cref_definer = None
                else:
                    obj = line.strip()
                    if cref_symbol is None:
                        continue
                    if cref_definer is None:
                        cref_definer = obj
                        self.defines.setdefault(cref_symbol, cref_definer)
                    else:
                        self.references.append((obj, cref_definer))


# ---------------------------------------------------------------------------
# ELF section names, to tell apart archive members with the same name

def elf_section_names(path):
    try:
        with open(path, 'rb') as f:
            data = f.read()
    except OSError:
        return set()
    if data[:4] != b'\x7fELF' or data[4] != 1:
        return set()
    endian = '<' if data[5] == 1 else '>'
    e_shoff, = struct.unpack_from(endian + 'I', data, 0x20)
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from(endian + 'HHH', data, 0x2E)
    sections = []
    for i in range(e_shnum):
        off = e_shoff + i * e_shentsize
        sh_name, sh_type, sh_flags, sh_addr, sh_offset, sh_size = struct.unpack_from(endian + 'IIIIII', data, off)
        sections.append((sh_name, sh_offset, sh_size))
    if e_shstrndx >= len(sections):
        return set()
    _, str_off, str_size = sections[e_shstrndx]
    strtab = data[str_off:str_off + str_size]
    names = set()
    for sh_name, _, _ in sections:
        end = strtab.find(b'\0', sh_name)
        names.add(strtab[sh_name:end].decode('ascii', 'replace'))
    return names


def parse_make_deps(path):
    '''target, prerequisites of a make dependency file'''
    with open(path, 'r', errors='replace') as f:
        text = f.read().replace('\\\n', ' ')
    first = text.split('\n')[0]
    if ':' not in first:
        return None, []
    target, deps = first.split(':', 1)
    return target.strip(), deps.split()


# ---------------------------------------------------------------------------

class Generator:

    def __init__(self, args):
        self.args = args
        self.srcroot = os.path.realpath(args.srcroot)
        self.builddir = os.path.realpath(args.build_dir or os.path.join(self.srcroot, "build", args.board))
        self.program = args.program
        self.problems = []      # failures under --strict
        self.waf_env = self._read_waf_env()
        self.git_cache = {}

    # -- helpers ------------------------------------------------------------
    def problem(self, msg):
        self.problems.append(msg)
        warn(msg)

    def canonical(self, path, base=None):
        '''path of a file relative to the source tree, or "@build/..." for generated files'''
        if not os.path.isabs(path):
            path = os.path.join(base or self.builddir, path)
        path = os.path.normpath(path)
        if path == self.builddir or path.startswith(self.builddir + os.sep):
            return "@build/" + os.path.relpath(path, self.builddir)
        if path.startswith(self.srcroot + os.sep):
            return os.path.relpath(path, self.srcroot)
        return path

    def source_path(self, canonical):
        if canonical.startswith("@build/"):
            return os.path.join(self.builddir, canonical[7:])
        if os.path.isabs(canonical):
            return canonical
        return os.path.join(self.srcroot, canonical)

    def _read_waf_env(self):
        env = {}
        cache = os.path.join(os.path.dirname(self.builddir), "c4che", "%s_cache.py" % os.path.basename(self.builddir))
        if not os.path.exists(cache):
            return env
        with open(cache) as f:
            for line in f:
                if ' = ' not in line:
                    continue
                key, value = line.split(' = ', 1)
                try:
                    env[key.strip()] = ast.literal_eval(value.strip())
                except (ValueError, SyntaxError):
                    pass
        return env

    def git_commit(self, path):
        '''commit the superproject pins for a submodule, or HEAD for "."'''
        if path in self.git_cache:
            return self.git_cache[path]
        if path == ".":
            commit = run_git(self.srcroot, ["rev-parse", "HEAD"])
        else:
            out = run_git(self.srcroot, ["ls-tree", "HEAD", path])
            commit = None
            if out and " commit " in out:
                commit = out.split()[2]
                actual = run_git(os.path.join(self.srcroot, path), ["rev-parse", "HEAD"])
                if actual and actual != commit:
                    self.problem("submodule %s is checked out at %s, not the pinned %s" % (path, actual, commit))
                    commit = actual
        self.git_cache[path] = commit
        return commit

    def built_commit(self):
        '''the commit the firmware was built from, as ap_version.h records it'''
        head = self.git_commit(".")
        try:
            with open(os.path.join(self.builddir, "ap_version.h")) as f:
                m = re.search(r'#define GIT_VERSION_EXTENDED "([0-9a-f]+)"', f.read())
        except OSError:
            m = None
        if m is None:
            self.problem("cannot read the commit the firmware was built from")
            return head or "NOASSERTION"
        built = m.group(1)
        if head and head.startswith(built):
            return head
        full = run_git(self.srcroot, ["rev-parse", "--verify", "--quiet", built + "^{commit}"])
        self.problem("the firmware was built from commit %s but the source tree is at %s" % (built, head))
        return full or built

    def git_dirty(self):
        out = run_git(self.srcroot, ["status", "--porcelain", "--untracked-files=no", "--ignore-submodules=dirty"])
        return bool(out)

    def read(self, relpath):
        with open(os.path.join(self.srcroot, relpath), 'r', errors='replace') as f:
            return f.read()

    # -- objects ------------------------------------------------------------
    def load_build_info(self):
        self.waf_objects = {}       # object path relative to build dir -> source canonical
        cc = os.path.join(self.builddir, "compile_commands.json")
        if os.path.exists(cc):
            with open(cc) as f:
                for entry in json.load(f):
                    args = entry.get("arguments") or entry.get("command", "").split()
                    out = entry.get("output")
                    if out is None:
                        for i, a in enumerate(args):
                            if a == "-o" and i + 1 < len(args):
                                out = args[i + 1]
                            elif a.startswith("-o") and len(a) > 2:
                                out = a[2:]
                    if out is None:
                        continue
                    directory = entry.get("directory", self.builddir)
                    outabs = os.path.normpath(os.path.join(directory, out))
                    rel = os.path.relpath(outabs, self.builddir)
                    self.waf_objects[rel] = self.canonical(os.path.join(directory, entry["file"]))
        else:
            warn("no compile_commands.json in %s" % self.builddir)
        self.waf_by_name = {}
        for rel in self.waf_objects:
            self.waf_by_name.setdefault(os.path.basename(rel), []).append(rel)

    def object_info(self, token):
        '''
        What a map input is. Returns a list of dicts with:
          source:  canonical source path, or None for a binary input
          archive: absolute path of a prebuilt archive the input came from
          deps:    canonical paths of headers it included
          object:  path of the object file, if known
        '''
        m = re.match(r'^(.*\.a)\((.*)\)$', token)
        if m:
            archive, member = m.group(1), m.group(2)
        else:
            archive, member = None, token
        archive_abs = os.path.normpath(os.path.join(self.builddir, archive)) if archive else None

        # ChibiOS make objects: libch.a and the objects in modules/ChibiOS/obj
        chibios_dir = os.path.join(self.builddir, "modules", "ChibiOS")
        in_libch = archive_abs is not None and archive_abs == os.path.join(chibios_dir, "libch.a")
        in_objdir = archive is None and os.path.normpath(os.path.join(self.builddir, member)).startswith(
            os.path.join(chibios_dir, "obj") + os.sep)
        if in_libch or in_objdir:
            dep = os.path.join(self.builddir, ".dep", os.path.basename(member) + ".d")
            if not os.path.exists(dep):
                return [dict(source=None, unresolved=token)]
            _, deps = parse_make_deps(dep)
            if not deps:
                return [dict(source=None, unresolved=token)]
            return [dict(source=self.canonical(deps[0]), deps=[self.canonical(d) for d in deps[1:]],
                         object=os.path.join(chibios_dir, "obj", os.path.basename(member)))]

        # waf objects, directly or in an archive waf built
        if archive is None:
            rel = os.path.normpath(member)
            if rel in self.waf_objects:
                return [self._waf_info(rel)]
            return [dict(source=None, unresolved=token)]
        if archive_abs.startswith(self.builddir + os.sep) and os.path.basename(archive_abs) != "libDSP.a":
            candidates = self.waf_by_name.get(member, [])
            if not candidates:
                for rel in self._object_index().get(member, []):
                    src = self._guess_source(rel)
                    if src:
                        self.waf_objects[rel] = src
                        candidates.append(rel)
            if len(candidates) == 1:
                return [self._waf_info(candidates[0])]
            if len(candidates) > 1:
                # several objects have this name: keep those that have one of
                # the sections the map put into the firmware
                wanted = self.map.sections.get(token, set())
                chosen = [c for c in candidates
                          if elf_section_names(os.path.join(self.builddir, c)) & wanted]
                if not chosen:
                    return [dict(source=None, unresolved=token)]
                return [self._waf_info(c) for c in chosen]
            return [dict(source=None, unresolved=token)]

        # prebuilt archives
        if os.path.basename(archive_abs) == "libDSP.a":
            src = os.path.join(self.srcroot, "libraries", "AP_GyroFFT", "CMSIS_5", "lib",
                               self._dsp_library_name())
            return [dict(source=self.canonical(src), archive=src, member=member)]
        return [dict(source=None, archive=archive_abs, member=member)]

    def _dsp_library_name(self):
        cortex = self.waf_env.get("CORTEX", "")
        return {"cortex-m4": "libarm_cortexM4lf_math.a", "cortex-m7": "libarm_cortexM7lfdp_math.a"}.get(cortex, "libDSP.a")

    def _object_index(self):
        if getattr(self, "_objindex", None) is None:
            self._objindex = {}
            for root, dirs, files in os.walk(self.builddir):
                for f in files:
                    if f.endswith(".o"):
                        rel = os.path.relpath(os.path.join(root, f), self.builddir)
                        self._objindex.setdefault(f, []).append(rel)
        return self._objindex

    def _guess_source(self, rel):
        '''source of a waf object that compile_commands.json does not list (e.g. assembler)'''
        m = re.match(r'^(.*)\.\d+\.o$', rel)
        if not m:
            return None
        for base in (self.srcroot, self.builddir):
            path = os.path.join(base, m.group(1))
            if os.path.exists(path):
                return self.canonical(path)
        return None

    def _waf_info(self, rel):
        objpath = os.path.join(self.builddir, rel)
        deps = []
        depfile = re.sub(r'\.o$', '.d', objpath)
        if os.path.exists(depfile):
            _, prereq = parse_make_deps(depfile)
            deps = [self.canonical(d) for d in prereq[1:]]
        return dict(source=self.waf_objects[rel], deps=deps, object=objpath)

    # -- components ---------------------------------------------------------
    def component_for(self, canonical):
        for comp in COMPONENTS:
            for prefix in comp["prefixes"]:
                if canonical == prefix or canonical.startswith(prefix):
                    return comp.get("merge_into", comp["key"])
        return None

    def toolchain_component(self, archive_abs):
        name = os.path.basename(archive_abs)
        for lib in TOOLCHAIN_LIBS:
            if re.match(lib["match"], name):
                return lib["key"]
        return None

    def analyse(self):
        mapfile = self.args.map
        if mapfile is None:
            # the link writes <program>.map next to its output: unpatched/ when
            # the ELF is patched afterwards, bin/ otherwise (bootloaders)
            mapfile = os.path.join(self.builddir, "unpatched", self.program + ".map")
            if not os.path.exists(mapfile):
                mapfile = os.path.join(self.builddir, "bin", self.program + ".map")
        if not os.path.exists(mapfile):
            raise SbomError("linker map %s not found" % mapfile)
        self.mapfile = mapfile
        self.map = LinkerMap(mapfile)
        self.load_build_info()

        self.comp = {}          # key -> dict(objects, sources, bytes, headers, archives)
        self.input_comp = {}    # map input token -> set of component keys
        self.unassigned = []
        self.discarded = sorted(set(self.map.members) - set(self.map.bytes))

        for token, nbytes in sorted(self.map.bytes.items()):
            infos = self.object_info(token)
            keys = set()
            for info in infos:
                if info.get("unresolved"):
                    self.problem("cannot find the source of linked object %s" % token)
                    self.unassigned.append(token)
                    continue
                if info.get("source") is None:
                    key = self.toolchain_component(info["archive"])
                    if key is None:
                        self.problem("no component for %s" % token)
                        self.unassigned.append(token)
                        continue
                else:
                    key = self.component_for(info["source"])
                    if key is None:
                        self.problem("no component for %s (source %s)" % (token, info["source"]))
                        self.unassigned.append(token)
                        continue
                c = self.comp.setdefault(key, dict(objects=set(), sources=set(), bytes=0,
                                                   headers=set(), archives=set()))
                c["objects"].add(token)
                if info.get("archive"):
                    c["archives"].add(info["archive"])
                elif info.get("source"):
                    c["sources"].add(info["source"])
                for d in info.get("deps", []):
                    c["headers"].add(d)
                keys.add(key)
            for key in keys:
                # objects with the same name in two components share the bytes
                self.comp[key]["bytes"] += nbytes // len(keys)
            self.input_comp[token] = keys

        # header-only components used by linked objects, and header dependencies
        self.header_deps = {}
        for key, c in list(self.comp.items()):
            for h in c["headers"]:
                hk = self.component_for(h)
                if hk is None or hk == key:
                    continue
                self.header_deps.setdefault(key, set()).add(hk)
                hc = self.comp.setdefault(hk, dict(objects=set(), sources=set(), bytes=0,
                                                   headers=set(), archives=set()))
                if self.comp_def(hk).get("header_only"):
                    hc["sources"].add(h)

        # header-only components only count if a header of theirs was used;
        # other components with only headers are dependencies, not contents
        for key in list(self.comp):
            c = self.comp[key]
            if not c["objects"] and not self.comp_def(key).get("header_only"):
                c["header_only_use"] = True

        # symbol references between components
        self.symbol_deps = {}
        for ref, definer in self.map.references:
            if ref not in self.input_comp or definer not in self.input_comp:
                continue
            for a in self.input_comp[ref]:
                for b in self.input_comp[definer]:
                    if a != b:
                        self.symbol_deps.setdefault(a, set()).add(b)

    def comp_def(self, key):
        for comp in COMPONENTS:
            if comp["key"] == key:
                return comp
        for lib in TOOLCHAIN_LIBS:
            if lib["key"] == key:
                return lib
        raise KeyError(key)

    def in_firmware(self, key):
        c = self.comp[key]
        return bool(c["objects"]) or (self.comp_def(key).get("header_only") and bool(c["sources"]))

    # -- licences -----------------------------------------------------------
    def check_headers(self):
        for key, c in self.comp.items():
            pattern = self.comp_def(key).get("header_check")
            if not pattern or not c["objects"]:
                continue
            for src in sorted(c["sources"]):
                path = self.source_path(src)
                try:
                    with open(path, 'r', errors='replace') as f:
                        head = ''.join(f.readline() for _ in range(40))
                except OSError:
                    continue
                if not re.search(pattern, head):
                    self.problem("%s is assigned to %s but its header does not match /%s/" % (src, key, pattern))

    @staticmethod
    def header_license(path):
        '''the licences a source file's header names, AND-ed, as an SPDX expression, or None'''
        found = Generator.header_licenses(path)
        return combine_licenses(found) if found else None

    @staticmethod
    def header_licenses(path):
        '''every licence notice in the first lines of a source file, as SPDX expressions'''
        try:
            with open(path, 'r', errors='replace') as f:
                head = ''.join(f.readline() for _ in range(120))
        except OSError:
            return []
        found = []

        def add(expr):
            if expr not in found:
                found.append(expr)

        for m in re.finditer(r'SPDX-License-Identifier:\s*([^\n*]+?)\s*(?:\*/|-->|$)', head, re.M):
            add(m.group(1).strip())
        for m in re.finditer(r'GNU (Lesser |Library )?General Public License', head):
            # a notice names its version in the sentences that follow
            window = head[max(0, m.start() - 200):m.start() + 500]
            kind = "LGPL" if m.group(1) else "GPL"
            if re.search(r'version 3', window):
                ver = "3.0"
            elif re.search(r'version 2', window):
                ver = "2.0" if kind == "GPL" else "2.1"
            else:
                continue
            later = re.search(r'any later\s+version', window)
            add("%s-%s-%s" % (kind, ver, "or-later" if later else "only"))
        if "Apache License" in head:
            add("Apache-2.0")
        if "Permission is hereby granted, free of charge" in head:
            add("MIT")
        for m in re.finditer(r'Redistribution and use in source and binary\s+forms', head):
            window = head[m.start():m.start() + 1500]
            add("BSD-3-Clause" if re.search(r'Neither the name|\b3\.\s', window) else "BSD-2-Clause")
        if "provided 'as-is'" in head and "Permission is granted to anyone to use this software" in head:
            add("Zlib")
        if re.search(r'(?i)(released to|placed in(to)?) (the )?public domain', head):
            add("LicenseRef-scancode-public-domain")
        if "Permission to use, copy, modify, and" in head and "distribute this software" in head:
            add("ISC-or-similar")
        return found

    def ardupilot_file_licenses(self, key):
        '''licences of linked ArduPilot files that are not ArduPilot's own'''
        found = {}
        files = set(self.comp[key]["sources"])
        files |= set(h for h in self.comp[key]["headers"] if self.component_for(h) == key)
        for src in sorted(files):
            if src.startswith("@build/"):
                continue
            override = None
            for pattern, expr in ARDUPILOT_FILE_LICENSES.items():
                if fnmatch.fnmatchcase(src, pattern):
                    override = expr
            lics = self.header_licenses(self.source_path(src))
            if override is not None:
                found.setdefault(override, []).append(src)
                continue
            if all(x in ("GPL-3.0-or-later", "GPL-3.0-only", "LGPL-3.0-or-later") for x in lics):
                # no header, or ArduPilot's licence (some files say "version 3")
                continue
            lic = combine_licenses(lics)
            self.problem("%s names licence %s in its header; review it and add it to ARDUPILOT_FILE_LICENSES" % (src, lic))
            found.setdefault(lic, []).append(src)
        return found

    def picolibc_licenses(self, key):
        '''licence of each linked picolibc file from SPDX tags or COPYING.picolibc'''
        root = "modules/picolibc"
        dep5 = parse_dep5(os.path.join(self.srcroot, root, "COPYING.picolibc"))
        per_file = {}
        for src in sorted(self.comp[key]["sources"]):
            if not src.startswith(root + "/"):
                continue
            rel = src[len(root) + 1:]
            lic = None
            tag = self.header_license(self.source_path(src))
            if tag and not tag.startswith("ISC-or"):
                lic = tag
            else:
                name = dep5_license(dep5, rel)
                if name is None:
                    lic = None
                else:
                    lic = PICOLIBC_LICENSE_MAP.get(name)
                    if lic is None:
                        lic = "LicenseRef-ArduPilot-picolibc-" + re.sub(r'[^A-Za-z0-9.-]', '-', name)
                        LICENSE_REFS.setdefault(lic, "https://github.com/picolibc/picolibc/blob/main/COPYING.picolibc")
            if lic is None:
                self.problem("no licence found for linked picolibc file %s" % src)
                lic = "LicenseRef-ArduPilot-picolibc-unknown"
                LICENSE_REFS.setdefault(lic, "https://github.com/picolibc/picolibc/blob/main/COPYING.picolibc")
            per_file.setdefault(lic, []).append(src)
        return per_file

    def notice_licenses(self, key, default):
        '''licences of a component's files from their notices; files with none take the default'''
        found = {}
        for src in sorted(self.comp[key]["sources"]):
            lics = [x for x in self.header_licenses(self.source_path(src)) if x != "ISC-or-similar"]
            found.setdefault(combine_licenses(lics) if lics else default, []).append(src)
        return found

    def newlib_libm_licenses(self, key):
        '''licence of each linked libm member, from NEWLIB_LIBM_LICENSES'''
        by_name = {}
        for lic, names in NEWLIB_LIBM_LICENSES.items():
            for name in names.split():
                by_name[name] = lic
        found = {}
        for obj in sorted(self.comp[key]["objects"]):
            member = re.sub(r'^.*\((.*)\)$', r'\1', obj)
            name = re.sub(r'\.o$', '', re.sub(r'^lib[a-z]*_a-', '', member))
            lic = by_name.get(name)
            if lic is None:
                self.problem("no licence known for libm member %s; add it to NEWLIB_LIBM_LICENSES" % member)
                lic = "LicenseRef-ArduPilot-newlib"
            found.setdefault(lic, []).append(member)
        return found

    def st_licenses(self, key):
        found = {}
        for src in sorted(self.comp[key]["sources"]):
            lic = self.header_license(self.source_path(src))
            if lic is None:
                with open(self.source_path(src), 'r', errors='replace') as f:
                    head = f.read(4000)
                if "BSD 3-Clause" in head or "opensource.org/licenses/BSD-3-Clause" in head:
                    lic = "BSD-3-Clause"
                elif "Apache" in head:
                    lic = "Apache-2.0"
                elif "LICENSE file" in head:
                    # "licensed under terms that can be found in the LICENSE
                    # file": the ChibiOS copy has no LICENSE file. ST
                    # publishes its CMSIS device components (cmsis_device_xx)
                    # under Apache-2.0, as the licence tables of its STM32Cube
                    # packages state.
                    lic = "Apache-2.0"
            if lic is None:
                self.problem("no licence found for %s" % src)
                continue
            found.setdefault(lic, []).append(src)
        return found

    COPYRIGHT_LINE = re.compile(r'\bcopyright\b\s*(?:\(c\)|\u00a9|:)?\s*(?:\(c\)|\u00a9)?\s*(?:\d{4}|\(c\)|\u00a9)',
                                re.I)

    def toolchain_copyright(self):
        '''the copyright statement of GCC's own headers, from the compiler waf used'''
        path = self.run_compiler(["-print-file-name=include/stddef.h"])
        if not path or not os.path.isabs(path):
            return None
        with open(path, 'r', errors='replace') as f:
            for line in f.read(4000).split('\n'):
                m = re.search(r'Copyright \(C\) [0-9, -]+ Free Software Foundation, Inc\.', line)
                if m:
                    return m.group(0)
        return None

    def copyright_text(self, key):
        '''the copyright statements in the headers of a component's linked files'''
        c = self.comp[key]
        if key in ("libgcc", "libstdcxx"):
            # libgcc and libstdc++ are part of GCC: the statement of the
            # compiler's own runtime headers applies
            return self.toolchain_copyright() or "NOASSERTION"
        if key == "newlib-libm":
            by_name = {}
            for statement, names in NEWLIB_LIBM_COPYRIGHTS.items():
                for name in names.split():
                    by_name.setdefault(name, []).append(statement)
            statements = set()
            for obj in c["objects"]:
                member = re.sub(r'^.*\((.*)\)$', r'\1', obj)
                name = re.sub(r'\.o$', '', re.sub(r'^lib[a-z]*_a-', '', member))
                if name not in by_name:
                    self.problem("no copyright known for libm member %s; add it to NEWLIB_LIBM_COPYRIGHTS" % member)
                statements.update(by_name.get(name, []))
            return "\n".join(sorted(statements)) if statements else "NOASSERTION"
        files = set(c["sources"])
        if self.comp_def(key).get("header_only") is not True:
            files |= set(h for h in c["headers"] if self.component_for(h) == key)
        statements = []
        for src in sorted(files):
            path = self.source_path(src)
            if path.endswith(".a"):
                continue
            try:
                with open(path, 'r', errors='replace') as f:
                    head = [f.readline() for _ in range(80)]
            except OSError:
                continue
            for line in head:
                if not self.COPYRIGHT_LINE.search(line) or re.search(r'#\s*define|"', line):
                    # not a statement, or a statement inside code (a string)
                    continue
                text = re.sub(r'^[\s/*#;!-]*(@copyright\s+)?', '', line)
                text = re.sub(r'[\s*/]*$', '', text)
                text = ' '.join(text.split())
                if 12 < len(text) < 200 and text not in statements:
                    statements.append(text)
        # the project's own statement, from the licence or header files named
        # in the component table, comes first; then those of its files
        project = []
        for relpath, nlines in self.comp_def(key).get("copyright_files", []):
            try:
                with open(os.path.join(self.srcroot, relpath), 'r', errors='replace') as f:
                    lines = f.read().split('\n')
            except OSError:
                continue
            for line in lines[:nlines or None]:
                if re.match(r'^[\s/*#;!-]*copyright\s*(\(c\)|\u00a9)', line, re.I):
                    text = ' '.join(re.sub(r'[\s*/]*$', '', re.sub(r'^[\s/*#;!-]*', '', line)).split())
                    if text not in project:
                        project.append(text)
        statements = project + sorted(x for x in statements if x not in project)
        return "\n".join(statements) if statements else "NOASSERTION"

    # -- versions -----------------------------------------------------------
    def component_version(self, d):
        v = d.get("version")
        if isinstance(v, str):
            return v
        kind, arg = v[0], v[1]
        try:
            if kind == "git":
                commit = self.git_commit(arg)
                return commit[:12] if commit else "NOASSERTION"
            if kind == "git-path":
                # no version of its own: BSI TR-03183-2 asks for the modification date
                stamp = run_git(self.srcroot, ["log", "-1", "--format=%ct", "--", arg])
                if not stamp:
                    return "NOASSERTION"
                if run_git(self.srcroot, ["rev-parse", "--is-shallow-repository"]) == "true":
                    warn("shallow clone: the date of %s may be the clone boundary" % arg)
                return datetime.datetime.fromtimestamp(int(stamp), datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
            if kind == "regex":
                m = re.search(v[2], self.read(arg), re.S)
                if not m:
                    raise SbomError("version not found in %s" % arg)
                return ".".join(m.groups())
            if kind == "chibios":
                text = self.read("modules/ChibiOS/os/rt/include/ch.h" if arg == "CH_KERNEL"
                                 else "modules/ChibiOS/os/hal/include/hal.h")
                parts = [re.search(r'#define %s_%s\s+(\d+)' % (arg, p), text).group(1)
                         for p in ("MAJOR", "MINOR", "PATCH")]
                return ".".join(parts)
            if kind == "cmsis-core":
                text = self.read(arg)
                major = re.search(r'__CM_CMSIS_VERSION_MAIN\s+\(\s*(\d+)U\)', text).group(1)
                minor = re.search(r'__CM_CMSIS_VERSION_SUB\s+\(\s*(\d+)U\)', text).group(1)
                return "%s.%s" % (major, minor)
            if kind == "vehicle":
                return self.vehicle_version()[1]
        except (OSError, AttributeError, SbomError) as e:
            self.problem("cannot read the version of %s: %s" % (d.get("name"), e))
            return "NOASSERTION"
        raise SbomError("unknown version kind %s" % kind)

    def vehicle_dir(self):
        counts = {}
        for token in self.map.bytes:
            for info in self.object_info(token):
                src = info.get("source") or ""
                for v in VEHICLE_DIRS:
                    if src.startswith(v + "/"):
                        counts[v] = counts.get(v, 0) + 1
        if not counts:
            return None
        return max(counts, key=counts.get)

    def vehicle_version(self):
        vdir = self.vehicle_dir()
        if vdir is None:
            return ("ArduPilot", "NOASSERTION")
        text = self.read(os.path.join(vdir, "version.h"))
        m = re.search(r'#define\s+THISFIRMWARE\s+"([^"]+?)\s+V([^"\s]+)"', text)
        if not m:
            return (vdir, "NOASSERTION")
        return (m.group(1), m.group(2))

    def waf_version(self):
        '''version of the waf in the tree, and the commit its submodule is at'''
        try:
            text = self.read("modules/waf/waflib/Context.py")
            version = re.search(r'^WAFVERSION\s*=\s*"([^"]+)"', text, re.M).group(1)
        except (OSError, AttributeError):
            self.problem("cannot read the waf version from modules/waf")
            version = "NOASSERTION"
        return version, self.git_commit("modules/waf")

    def configure_options(self):
        '''waf options the build was configured with that differ from their defaults'''
        options = self.waf_env.get("OPTIONS", {})
        code = ("import json, os, sys; sys.path.insert(0, os.path.join(os.getcwd(), 'modules', 'waf'))\n"
                "from waflib import Context, Options  # noqa: F401 (registers the options context)\n"
                "Context.run_dir = Context.top_dir = Context.launch_dir = os.getcwd()\n"
                "Context.waf_dir = os.path.join(os.getcwd(), 'modules', 'waf')\n"
                "ctx = Context.create_context('options'); ctx.recurse([os.getcwd()])\n"
                "r = ctx.parser.parse_args([]); r = r[0] if isinstance(r, tuple) else r\n"
                "print(json.dumps(vars(r), default=str))\n")
        try:
            out = subprocess.run([sys.executable, "-c", code], cwd=self.srcroot, capture_output=True,
                                 text=True, check=True).stdout
            defaults = json.loads(out.strip().split('\n')[-1])
        except (OSError, subprocess.CalledProcessError, ValueError):
            warn("cannot read waf's option defaults; listing every option that is set")
            defaults = {}
        generic = {"jobs", "colors", "prefix", "bindir", "libdir", "destdir", "out", "top", "verbose",
                   "progress_bar", "targets", "files", "zones", "keep", "pyc", "pyo"}
        changed = []
        for k in sorted(options):
            v = options[k]
            if k in generic or k.startswith("no_lock"):
                continue
            if k in defaults:
                if str(v) == str(defaults[k]) or (v in (None, False, '') and defaults[k] in (None, False, '', 'None')):
                    continue
            elif v in (None, False, '', 0, []):
                continue
            changed.append((k, v))
        return changed

    def build_parameters(self):
        '''the parameters of the build, with machine paths replaced by ${SRCROOT} and ${BUILDDIR}'''
        def portable(value):
            if isinstance(value, (list, tuple)):
                value = " ".join(shlex.quote(str(x)) for x in value)
            value = str(value).replace(self.builddir, "${BUILDDIR}").replace(self.srcroot, "${SRCROOT}")
            return value
        params = [("board", self.args.board), ("program", self.program)]
        for k, v in self.configure_options():
            params.append(("waf configure --%s" % k.replace("_", "-"), portable(v)))
        for k in ("APJ_BOARD_ID", "APJ_BOARD_TYPE", "CORTEX", "BOARD_FLASH_SIZE", "CPU_FLAGS", "CFLAGS",
                  "CXXFLAGS", "LINKFLAGS", "DEFINES", "CHIBIOS_BUILD_FLAGS"):
            if k in self.waf_env:
                params.append((k, portable(self.waf_env[k])))
        hwdef_dat = self.waf_env.get("HWDEF")
        if hwdef_dat:
            params.append(("HWDEF", portable(hwdef_dat)))
        # the board definition: every #define of hwdef.h except pin and DMA assignments
        try:
            with open(os.path.join(self.builddir, "hwdef.h"), 'r', errors='replace') as f:
                text = f.read().replace('\\\n', ' ')
        except OSError:
            text = ""
        for m in re.finditer(r'^#define\s+(\w+)(?:[ \t]+(.*))?$', text, re.M):
            name, value = m.group(1), (m.group(2) or "").strip()
            if "PAL_LINE" in value or "PAL_PORT" in value or name.startswith("HAL_GPIO_PIN_") or "DMA" in name:
                continue
            params.append(("hwdef.h:" + name, " ".join(value.split()) or "(defined)"))
        return params

    def compiler(self):
        '''the compiler driver waf links with, and the multilib flags of the board'''
        cc = self.waf_env.get("LINK_CXX") or self.waf_env.get("CXX") or self.waf_env.get("CC")
        if not cc:
            raise SbomError("no compiler in the waf configuration of %s; run waf configure" % self.builddir)
        cc = list(cc) if isinstance(cc, (list, tuple)) else [cc]
        flags = [f for f in self.waf_env.get("LINKFLAGS", [])
                 if re.match(r'^-m(cpu|fpu|float-abi|thumb|arch)\b', f)]
        return cc, flags

    def run_compiler(self, args, stdin=None):
        cc, flags = self.compiler()
        try:
            return subprocess.run(cc + flags + args, input=stdin, capture_output=True, text=True,
                                  check=True).stdout.strip()
        except (OSError, subprocess.CalledProcessError) as e:
            self.problem("running %s failed: %s" % (" ".join(cc + args), e))
            return None

    def toolchain_versions(self):
        '''versions of the compiler waf used and of its runtime libraries'''
        cc, _ = self.compiler()
        out = dict(driver=cc[-1], ident=None, gcc="NOASSERTION", newlib="NOASSERTION", dist=None)
        version = self.run_compiler(["--version"])
        if version:
            out["ident"] = version.split('\n')[0]
            out["dist"] = toolchain_distribution(out["ident"])
        full = self.run_compiler(["-dumpfullversion"])
        if full:
            out["gcc"] = full
        configured = ".".join(self.waf_env.get("CC_VERSION", ()))
        if configured and full and configured != full:
            self.problem("waf configured with gcc %s but %s reports %s" % (configured, cc[-1], full))
        nv = self.run_compiler(["-E", "-dM", "-x", "c", "-"], stdin="#include <_newlib_version.h>\n")
        m = re.search(r'#define _NEWLIB_VERSION "([^"]+)"', nv or "")
        if m:
            out["newlib"] = m.group(1)
        # the archives in the map must be the ones this compiler links
        expected = {}
        libgcc = self.run_compiler(["-print-libgcc-file-name"])
        if libgcc:
            expected["libgcc.a"] = os.path.realpath(libgcc)
        for lib in ("libm.a", "libc.a", "libstdc++_nano.a", "libstdc++.a"):
            path = self.run_compiler(["-print-file-name=" + lib])
            if path and os.path.isabs(path):
                expected[lib] = os.path.realpath(path)
        for loaded in self.map.loaded:
            name = os.path.basename(loaded)
            if not os.path.isabs(loaded) or self.canonical(loaded) != os.path.normpath(loaded):
                # built by ArduPilot (picolibc's libc.a), not taken from the toolchain
                continue
            if name in expected and os.path.realpath(loaded) != expected[name]:
                self.problem("the link used %s but %s uses %s" % (loaded, cc[-1], expected[name]))
        return out

    # -- ROMFS and release files ---------------------------------------------
    def romfs_files(self):
        files = []
        for name, path in self.waf_env.get("ROMFS_FILES", []):
            if not os.path.isabs(path):
                path = os.path.join(self.srcroot, path)
            if not os.path.exists(path):
                self.problem("ROMFS file %s (%s) not found" % (name, path))
                continue
            canonical = self.canonical(path)
            tracked = None
            last_commit = None
            if not canonical.startswith("@build/") and not os.path.isabs(canonical):
                tracked = run_git(self.srcroot, ["ls-files", "-s", "--", canonical])
                last_commit = run_git(self.srcroot, ["log", "-1", "--format=%H", "--", canonical]) or None
            files.append(dict(name=name, path=path, canonical=canonical,
                              tracked=bool(tracked), last_commit=last_commit))
        return files

    def release_files(self):
        bindir = os.path.join(self.builddir, "bin")
        out = []
        if self.args.release_file:
            for spec in self.args.release_file:
                path, _, name = spec.partition('=')
                out.append((path, name or os.path.basename(path)))
            return out
        for suffix in self.args.release_suffix or DEFAULT_RELEASE_SUFFIXES:
            path = os.path.join(bindir, self.program + suffix)
            if os.path.exists(path):
                out.append((path, os.path.basename(path)))
        elf = os.path.join(bindir, self.program)
        if self.args.include_elf and os.path.exists(elf):
            out.append((elf, self.program + ".elf" if out else self.program))
        return out

    @staticmethod
    def release_kind(name):
        for suffix in sorted(RELEASE_FILE_KINDS, key=len, reverse=True):
            if name.endswith(suffix):
                return RELEASE_FILE_KINDS[suffix]
        return ("application/octet-stream", ["firmware"], "firmware file")

    # -- SPDX ----------------------------------------------------------------
    def build_document(self):
        args = self.args
        if args.timestamp:
            created = args.timestamp
        elif os.environ.get("SOURCE_DATE_EPOCH"):
            created = datetime.datetime.fromtimestamp(int(os.environ["SOURCE_DATE_EPOCH"]), datetime.timezone.utc)
            created = created.strftime("%Y-%m-%dT%H:%M:%SZ")
        else:
            created = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

        head = self.built_commit()
        vehicle_name, vehicle_version = self.vehicle_version()
        board = args.board
        releases = self.release_files()
        release_hashes = [(name, sha(path, "sha512")) for path, name in releases]

        url_base = args.download_url_base.rstrip('/') if args.download_url_base else None
        doc_name = args.output_name or (self.program + ".spdx3.json")
        if url_base:
            namespace = "%s/%s" % (url_base, doc_name)
        else:
            seed = json.dumps([head, board, self.program, release_hashes])
            namespace = "https://spdx.org/spdxdocs/ArduPilot-%s-%s-%s" % (
                board, self.program, uuid.uuid5(uuid.NAMESPACE_URL, seed))

        graph = []
        ids = {}

        def spdx_id(kind, key):
            return "%s#SPDXRef-%s-%s" % (namespace, kind, re.sub(r'[^A-Za-z0-9.-]', '-', key))

        def add(element):
            element.setdefault("creationInfo", "_:creationinfo")
            graph.append(element)
            return element["spdxId"]

        def agent(name):
            if name in ids:
                return ids[name]
            el = dict(type="Organization", spdxId=spdx_id("Organization", name), name=name)
            url = AGENTS.get(name)
            if url:
                el["externalIdentifier"] = [dict(type="ExternalIdentifier", externalIdentifierType="urlScheme",
                                                 identifier=url)]
            ids[name] = add(el)
            return ids[name]

        license_ids = {}

        def license_expr(expr):
            if expr in license_ids:
                return license_ids[expr]
            el = dict(type="simplelicensing_LicenseExpression",
                      spdxId=spdx_id("License", hashlib.sha1(expr.encode()).hexdigest()[:12]),
                      simplelicensing_licenseExpression=expr)
            refs = sorted(set(re.findall(r'LicenseRef-[A-Za-z0-9.-]+', expr)))
            if refs:
                el["simplelicensing_customIdToUri"] = [
                    dict(type="DictionaryEntry", key=r, value=LICENSE_REFS[r]) for r in refs]
            license_ids[expr] = add(el)
            return license_ids[expr]

        rel_count = [0]

        def relationship(frm, rtype, to, completeness=None, comment=None):
            rel_count[0] += 1
            el = dict(type="Relationship", spdxId=spdx_id("Relationship", str(rel_count[0])),
                      relationshipType=rtype, to=to)
            el["from"] = frm
            if completeness:
                el["completeness"] = completeness
            if comment:
                el["comment"] = comment
            return add(el)

        def identifiers(key, version, commit):
            '''software_packageUrl and externalIdentifier of a package'''
            purl = None
            ext = []
            for template in PACKAGE_IDS.get(key, []):
                value = template.format(version=version, commit=commit or "", ardupilot=head)
                if "@#" in value or value.endswith("@") or "NOASSERTION" in value:
                    continue
                kind = "cpe23" if value.startswith("cpe:2.3:") else "packageUrl"
                if kind == "packageUrl" and purl is None:
                    purl = value
                ext.append(dict(type="ExternalIdentifier", externalIdentifierType=kind, identifier=value))
            if purl is None:
                self.problem("package %s has no package URL" % key)
            return purl, ext

        def hashes(path, *algos):
            return [dict(type="Hash", algorithm=a, hashValue=sha(path, a)) for a in algos]

        # creation info
        ardupilot = agent(ARDUPILOT_ORG)
        # SPDX 3 has no version property for a Tool: the name carries it,
        # as name-version, and the package URL of the script pins the commit
        tool = add(dict(type="Tool", spdxId=spdx_id("Tool", "generate_sbom"),
                        # tools such as sbomqs take the text after the last "-" as the
                        # version, so 4.8.0-dev is written 4.8.0_dev
                        name="%s-%s" % (TOOL_NAME, vehicle_version.replace("-", "_")),
                        externalIdentifier=[dict(
                            type="ExternalIdentifier", externalIdentifierType="packageUrl",
                            identifier="pkg:github/ArduPilot/ardupilot@%s#Tools/scripts/generate_sbom.py" % head)],
                        comment="ArduPilot SBOM generator from ArduPilot %s, commit %s" % (vehicle_version, head)))
        creation = {"type": "CreationInfo", "@id": "_:creationinfo", "specVersion": "3.0.1",
                    "created": created, "createdBy": [ardupilot], "createdUsing": [tool]}
        graph.insert(0, creation)

        # the firmware
        fw_comment = ("%s for board %s, built from ArduPilot commit %s." % (vehicle_name, board, head))
        if self.git_dirty():
            fw_comment += " The source tree had uncommitted changes."
            self.problem("the source tree has uncommitted changes")
        toolchain = self.toolchain_versions()
        if toolchain["ident"]:
            fw_comment += " Compiler: %s." % toolchain["ident"]
        fw_purl = "pkg:generic/ardupilot/%s@%s?%s" % (
            self.program, quote(vehicle_version, safe=""),
            urlencode([("board", board), ("vcs_url", "git+https://github.com/ArduPilot/ardupilot@%s" % head)]
                      + ([("download_url", url_base)] if url_base else [])))
        firmware = add(dict(
            type="software_Package", spdxId=spdx_id("Package", "firmware"),
            name="%s firmware for %s" % (vehicle_name, board),
            software_packageVersion=vehicle_version,
            software_primaryPurpose="firmware",
            originatedBy=[ardupilot], suppliedBy=ardupilot,
            software_downloadLocation=url_base or "NOASSERTION",
            software_homePage="https://ardupilot.org",
            software_sourceInfo="built from https://github.com/ArduPilot/ardupilot commit %s" % head,
            software_packageUrl=fw_purl,
            externalIdentifier=[dict(type="ExternalIdentifier", externalIdentifierType="packageUrl",
                                     identifier=fw_purl)],
            # filled below with the statements of all its components
            software_copyrightText="NOASSERTION",
            externalRef=[dict(type="ExternalRef", externalRefType="vcs",
                              locator=["git+https://github.com/ArduPilot/ardupilot@%s" % head])],
            comment=fw_comment))

        # the compiler: a build tool, not delivered with the firmware, so it
        # is a Tool the firmware uses rather than a component (package) of it
        dist = toolchain["dist"]
        cc_purl, cc_ids = identifiers("compiler", toolchain["gcc"], None)
        cc_comment = "Compiler waf built and linked the firmware with: %s (%s), GCC %s, licensed GPL-3.0-or-later." % (
            toolchain["driver"], toolchain["ident"] or "version unknown", toolchain["gcc"])
        compiler = add(dict(
            type="Tool", spdxId=spdx_id("Tool", "compiler"),
            name="%s-%s" % (dist["name"].replace(" ", "_") if dist else os.path.basename(toolchain["driver"]),
                            toolchain["gcc"]),
            externalIdentifier=cc_ids,
            externalRef=[dict(type="ExternalRef", externalRefType="binaryArtifact",
                              locator=[u for u in (dist["download"], dist["upstream"]) if u != "NOASSERTION"])]
            if dist else [],
            comment=" ".join(x for x in [cc_comment, dist["comment"] if dist else None] if x)))
        if not graph[-1]["externalRef"]:
            del graph[-1]["externalRef"]
        # waf, the build system
        waf_version, waf_commit = self.waf_version()
        waf_el = dict(type="Tool", spdxId=spdx_id("Tool", "waf"),
                      name="waf-%s" % waf_version,
                      comment="Build system: waf %s from ArduPilot's waf submodule (modules/waf)." % waf_version)
        if waf_commit:
            waf_el["externalIdentifier"] = [dict(type="ExternalIdentifier", externalIdentifierType="packageUrl",
                                                 identifier="pkg:github/ArduPilot/waf@%s" % waf_commit)]
        waf_tool = add(waf_el)
        relationship(firmware, "usesTool", [compiler, waf_tool], completeness="complete")

        # released files
        release_ids = []
        if not releases:
            self.problem("no released firmware files found to describe")
        for (path, name), (_, _) in zip(releases, release_hashes):
            media, purposes, desc = self.release_kind(name)
            el = dict(type="software_File", spdxId=spdx_id("File", "release-" + name), name=name,
                      software_primaryPurpose="firmware", software_additionalPurpose=purposes,
                      contentType=media,
                      verifiedUsing=hashes(path, "sha512", "sha256"),
                      comment="%s. %s" % (desc, BSI_COMMENT))
            if url_base:
                el["externalRef"] = [dict(type="ExternalRef", externalRefType="binaryArtifact",
                                          locator=["%s/%s" % (url_base, name)])]
            fid = add(el)
            release_ids.append(fid)
            relationship(firmware, "hasDistributionArtifact", [fid])

        # source archives: one software_File per repository and commit, which
        # "generates" the components built from it (BSI source code URI)
        source_files = {}

        def source_archive(repo_url, commit, key):
            if (repo_url, commit) not in source_files:
                name = "%s-%s.tar.gz" % (repo_url.rstrip("/").split("/")[-1], commit)
                fid = add(dict(type="software_File", spdxId=spdx_id("File", "source-" + name), name=name,
                               software_primaryPurpose="source",
                               externalRef=[dict(type="ExternalRef", externalRefType="sourceArtifact",
                                                 locator=["%s/archive/%s.tar.gz" % (repo_url, commit)]),
                                            dict(type="ExternalRef", externalRefType="vcs",
                                                 locator=["git+%s@%s" % (repo_url, commit)])],
                               comment="source code at the commit the firmware was built from"))
                source_files[(repo_url, commit)] = (fid, [])
            source_files[(repo_url, commit)][1].append(key)

        if re.fullmatch(r'[0-9a-f]{40}', head):
            source_archive("https://github.com/ArduPilot/ardupilot", head, firmware)

        # components
        comp_ids = {}
        contained = []
        licenses_used = []
        for key in self.ordered_components():
            d = self.comp_def(key)
            c = self.comp[key]
            if key in [t["key"] for t in TOOLCHAIN_LIBS]:
                version = toolchain[d["version"]]
            else:
                version = self.component_version(d)
            el = dict(type="software_Package", spdxId=spdx_id("Package", key), name=d["name"],
                      software_packageVersion=version,
                      software_primaryPurpose=d.get("purpose", "library"),
                      originatedBy=[agent(d["supplier"])], suppliedBy=agent(d["supplier"]))
            if d.get("homepage"):
                el["software_homePage"] = d["homepage"]
            ext_refs = []
            ext_ids = []
            commit = None
            repo = d.get("repo")
            if repo:
                commit = self.git_commit(repo[1])
                if commit:
                    el["software_downloadLocation"] = "git+%s@%s" % (repo[0], commit)
                    ext_refs.append(dict(type="ExternalRef", externalRefType="vcs",
                                         locator=["git+%s@%s" % (repo[0], commit)]))
                    ext_refs.append(dict(type="ExternalRef", externalRefType="sourceArtifact",
                                         locator=["%s/tree/%s" % (repo[0], commit)]))
            if d.get("generator"):
                gcommit = self.git_commit(d["generator"][1])
                if gcommit:
                    ext_refs.append(dict(type="ExternalRef", externalRefType="buildMeta",
                                         locator=["git+%s@%s" % (d["generator"][0], gcommit)],
                                         comment="code generator"))
            purl, ext_ids = identifiers(key, version, commit)
            if purl:
                el["software_packageUrl"] = purl
            el["software_copyrightText"] = self.copyright_text(key)
            if ext_refs:
                el["externalRef"] = ext_refs
            if ext_ids:
                el["externalIdentifier"] = ext_ids
            if "software_downloadLocation" not in el:
                el["software_downloadLocation"] = "NOASSERTION"

            if key in [t["key"] for t in TOOLCHAIN_LIBS] and dist:
                # linked from the toolchain: its distributor supplied the binary
                el["suppliedBy"] = agent(dist["supplier"])
                el["software_downloadLocation"] = dist["download"]
                d = dict(d, comment="%s From %s." % (d.get("comment", ""), dist["name"]))
            stats = self.component_stats(key)
            el["comment"] = " ".join(x for x in [d.get("comment"), stats] if x)
            pid = add(el)
            comp_ids[key] = pid
            if repo and commit:
                source_archive(repo[0], commit, pid)
            contained.append(pid)

            # a component compiled into the firmware is delivered inside the
            # released firmware files: they are its distribution artifacts
            # (BSI TR-03183-2 filename, hash and properties of the deployable form)
            if release_ids:
                relationship(pid, "hasDistributionArtifact", release_ids,
                             comment="compiled into the firmware; delivered inside these files")

            # prebuilt archives are also distribution files of the component,
            # as its supplier ships it (not deployed on their own)
            for archive in sorted(c["archives"]):
                fid = add(dict(type="software_File",
                               spdxId=spdx_id("File", key + "-" + os.path.basename(archive)),
                               name=os.path.basename(archive),
                               software_primaryPurpose="library",
                               software_additionalPurpose=["archive", "container"],
                               verifiedUsing=hashes(archive, "sha512"),
                               comment="static library linked into the firmware. " + BSI_COMMENT))
                relationship(pid, "hasDistributionArtifact", [fid])

            declared, concluded = self.component_licenses(key, d)
            relationship(pid, "hasDeclaredLicense", [license_expr(declared)])
            relationship(pid, "hasConcludedLicense", [license_expr(concluded)])
            licenses_used.append(concluded)

        # ROMFS
        for f in self.romfs_files():
            purpose = "firmware" if f["name"].endswith(".bin") else "configuration"
            props = ["executable", "archive", "firmware"] if purpose == "firmware" else ["container"]
            el = dict(type="software_File", spdxId=spdx_id("File", "romfs-" + f["name"]),
                      name=f["name"], software_primaryPurpose=purpose,
                      software_additionalPurpose=props,
                      verifiedUsing=hashes(f["path"], "sha512"))
            comment = "embedded in the firmware's ROMFS from %s." % f["canonical"]
            if f["tracked"]:
                el["externalIdentifier"] = [dict(type="ExternalIdentifier", externalIdentifierType="gitoid",
                                                 identifier="gitoid:blob:sha1:%s" % git_blob_id(f["path"]))]
                if f["last_commit"]:
                    comment += " Last changed in commit %s." % f["last_commit"]
            if purpose == "firmware":
                comment += (" Prebuilt binary; its own components are not listed here and its licence "
                            "is not asserted until it has an SBOM of its own.")
            el["comment"] = comment + " " + BSI_COMMENT
            fid = add(el)
            contained.append(fid)
            if purpose == "firmware":
                relationship(fid, "hasConcludedLicense", [SPDX_NOASSERTION_LICENSE])
            else:
                relationship(fid, "hasConcludedLicense", [license_expr("GPL-3.0-or-later")])
                licenses_used.append("GPL-3.0-or-later")
            # a prebuilt binary's contents are unknown here; a data file contains nothing
            if purpose == "firmware":
                relationship(fid, "contains", [SPDX_NOASSERTION_ELEMENT], completeness="noAssertion")
            else:
                relationship(fid, "contains", [SPDX_NONE_ELEMENT], completeness="complete")

        # the firmware combines its components: its copyright text is all of theirs
        fw_el = next(e for e in graph if e.get("spdxId") == firmware)
        fw_statements = set()
        for e in graph:
            if e.get("spdxId") in comp_ids.values():
                text = e.get("software_copyrightText", "NOASSERTION")
                if text != "NOASSERTION":
                    fw_statements.update(text.split("\n"))
        fw_el["software_copyrightText"] = "\n".join(sorted(fw_statements)) if fw_statements else "NOASSERTION"

        for fid, targets in source_files.values():
            relationship(fid, "generates", targets)

        # the build: configuration, flags and board definition (SPDX Build profile)
        hwdef_h = os.path.join(self.builddir, "hwdef.h")
        build_inputs = [fid for fid, _ in source_files.values()]
        if os.path.exists(hwdef_h):
            build_inputs.append(add(dict(
                type="software_File", spdxId=spdx_id("File", "hwdef.h"), name="hwdef.h",
                software_primaryPurpose="configuration",
                verifiedUsing=hashes(hwdef_h, "sha512"),
                comment=("Board configuration header generated from the board's hwdef.dat at configure time; "
                         "its definitions are listed as parameters of the build."))))
        else:
            self.problem("no hwdef.h in %s" % self.builddir)
        build_el = dict(type="build_Build", spdxId=spdx_id("Build", "firmware"),
                        build_buildType="https://ardupilot.org/spdx/build-type/waf-chibios/v1",
                        build_buildId="%s-%s-%s" % (head[:12], board, self.program),
                        build_configSourceEntrypoint=["bin/%s" % self.program],
                        build_parameter=[dict(type="DictionaryEntry", key=k, value=v)
                                         for k, v in self.build_parameters()],
                        build_environment=[dict(type="DictionaryEntry", key=k, value=v)
                                           for k, v in (("compiler", toolchain["ident"]),
                                                        ("waf", waf_version)) if v],
                        comment=("How the firmware was built. Paths are given relative to ${SRCROOT}, the "
                                 "ArduPilot source tree, and ${BUILDDIR}, the board's build directory."))
        hwdef_dat = self.waf_env.get("HWDEF")
        if hwdef_dat and os.path.exists(hwdef_dat) and self.canonical(hwdef_dat) != hwdef_dat:
            build_el["build_configSourceUri"] = ["https://github.com/ArduPilot/ardupilot/blob/%s/%s" % (
                head, self.canonical(hwdef_dat))]
            build_el["build_configSourceDigest"] = hashes(hwdef_dat, "sha512")
        build = add(build_el)
        relationship(build, "usesTool", [compiler, waf_tool], completeness="complete")
        relationship(build, "hasInput", build_inputs)
        if release_ids:
            relationship(build, "hasOutput", release_ids)

        # firmware contents and licence
        relationship(firmware, "contains", contained, completeness="complete",
                     comment="every object linked into the firmware is assigned to one of these components")
        relationship(firmware, "hasDeclaredLicense", [license_expr("GPL-3.0-or-later")])
        relationship(firmware, "hasConcludedLicense", [license_expr(combine_licenses(licenses_used))])

        # dependencies between components
        for key in self.ordered_components():
            deps = set(self.symbol_deps.get(key, set())) | set(self.header_deps.get(key, set()))
            deps = sorted(comp_ids[k] for k in deps if k in comp_ids)
            relationship(comp_ids[key], "dependsOn", deps or [SPDX_NONE_ELEMENT], completeness="complete",
                         comment="symbol references from the linker's cross reference table and headers included")

        # every package needs both licences (BSI distribution and original licence)
        for e in graph:
            if e.get("type") != "software_Package":
                continue
            for rtype in ("hasConcludedLicense", "hasDeclaredLicense"):
                if not any(r.get("type") == "Relationship" and r.get("from") == e["spdxId"]
                           and r["relationshipType"] == rtype for r in graph):
                    self.problem("package %s has no %s" % (e["name"], rtype))

        # the SBOM and the document
        all_ids = [e["spdxId"] for e in graph if "spdxId" in e]
        sbom = add(dict(type="software_Sbom", spdxId=spdx_id("Sbom", "firmware"),
                        name="SBOM of %s" % self.program,
                        software_sbomType=["build"],
                        profileConformance=["core", "software", "simpleLicensing", "build"],
                        rootElement=[firmware], element=all_ids))
        data_license = license_expr("CC0-1.0")
        add(dict(type="SpdxDocument", spdxId=namespace, name="%s %s %s" % (vehicle_name, board, vehicle_version),
                 profileConformance=["core", "software", "simpleLicensing", "build"],
                 dataLicense=data_license,
                 rootElement=[sbom], element=all_ids + [sbom],
                 comment="Generated from the linker map %s." % os.path.relpath(self.mapfile, self.srcroot)))
        return {"@context": SPDX_CONTEXT, "@graph": graph}

    def ordered_components(self):
        order = [c["key"] for c in COMPONENTS] + [t["key"] for t in TOOLCHAIN_LIBS]
        return [k for k in order if k in self.comp and self.in_firmware(k)]

    def component_stats(self, key):
        c = self.comp[key]
        if c["objects"] and c["archives"] and key in [t["key"] for t in TOOLCHAIN_LIBS]:
            members = sorted(re.sub(r'^.*\((.*)\)$', r'\1', o) for o in c["objects"])
            return "%u linked members (%s), %u bytes of the firmware." % (len(members), " ".join(members), c["bytes"])
        if c["objects"]:
            return "%u linked objects, %u bytes of the firmware." % (len(c["objects"]), c["bytes"])
        return "Header-only: %u headers included by linked objects." % len(c["sources"])

    def component_licenses(self, key, d):
        declared = None if d.get("declared_from_files") else d.get("license")
        if d.get("per_file_license"):
            if key == "picolibc":
                found = self.picolibc_licenses(key)
            elif key == "newlib-libm":
                found = self.newlib_libm_licenses(key)
            elif key == "mavlink-generated":
                found = self.notice_licenses(key, d["license"])
            elif key == "st-cmsis-device":
                found = self.st_licenses(key)
            else:
                found = self.ardupilot_file_licenses(key)
            exprs = list(found.keys())
            if declared:
                exprs.insert(0, declared)
            concluded = combine_licenses(exprs) if exprs else "NOASSERTION"
            self.file_licenses = getattr(self, "file_licenses", {})
            self.file_licenses[key] = found
            return (declared or concluded, concluded)
        return (declared, d.get("concluded", declared))

    # -- report -------------------------------------------------------------
    def report(self):
        lines = []
        total = sum(self.map.bytes.values())
        lines.append("linked inputs: %u (%u bytes in allocated sections); archive members pulled in "
                     "but wholly discarded: %u" % (len(self.map.bytes), total, len(self.discarded)))
        for key in self.ordered_components():
            c = self.comp[key]
            d = self.comp_def(key)
            if c["objects"]:
                lines.append("  %-22s %-38s %4u objects %8u bytes" % (key, d["name"], len(c["objects"]), c["bytes"]))
            else:
                lines.append("  %-22s %-38s %4u headers (header-only)" % (key, d["name"], len(c["sources"])))
        for key in sorted(self.comp):
            if not self.in_firmware(key):
                lines.append("  (not in firmware: %s, headers only)" % key)
        for key, found in sorted(getattr(self, "file_licenses", {}).items()):
            for lic, files in sorted(found.items()):
                lines.append("  licence %s / %s: %u files, e.g. %s" % (key, lic, len(files), files[0]))
        if self.unassigned:
            lines.append("UNASSIGNED: %u" % len(self.unassigned))
        return "\n".join(lines)


def balanced(s):
    depth = 0
    for ch in s:
        depth += {"(": 1, ")": -1}.get(ch, 0)
        if depth < 0:
            return False
    return depth == 0


def split_and(expr):
    '''the terms of an SPDX expression's top-level AND, without redundant parentheses'''
    terms = []
    depth = 0
    current = ""
    for t in re.split(r'(\(|\)|\s+AND\s+)', expr):
        if t == "(":
            depth += 1
        elif t == ")":
            depth -= 1
        if depth == 0 and re.fullmatch(r'\s+AND\s+', t):
            terms.append(current.strip())
            current = ""
        else:
            current += t
    terms.append(current.strip())
    out = []
    for t in terms:
        if t.startswith("(") and t.endswith(")") and balanced(t[1:-1]):
            inner = split_and(t[1:-1].strip())
            if len(inner) > 1 or not re.search(r'\sOR\s', inner[0]):
                out.extend(inner)
                continue
            t = inner[0]
        out.append(t)
    return [t for t in out if t]


def toolchain_distribution(ident):
    '''the known toolchain distribution a compiler --version line names, or None'''
    for t in TOOLCHAIN_DISTRIBUTIONS:
        m = re.search(t["match"], ident)
        if m:
            fields = dict(release=m.group(1), arch=platform.machine())
            fields["download"] = t["download"].format(**fields)
            fields["upstream"] = t["upstream"]
            return dict(name=t["name"].format(**fields), supplier=t["supplier"],
                        download=fields["download"], upstream=t["upstream"],
                        comment=t["comment"].format(**fields))
    return None


def combine_licenses(exprs):
    '''AND of several SPDX expressions, without duplicate terms'''
    seen = []
    for e in exprs:
        for term in split_and(e) if e else []:
            if term not in seen:
                seen.append(term)
    if not seen:
        return "NOASSERTION"
    if len(seen) == 1:
        return seen[0]
    return " AND ".join("(%s)" % t if re.search(r'\sOR\s', t) else t for t in seen)


# ---------------------------------------------------------------------------
# Debian machine readable copyright files (COPYING.picolibc)

def parse_dep5(path):
    paragraphs = []
    if not os.path.exists(path):
        return paragraphs
    with open(path, 'r', errors='replace') as f:
        text = f.read()
    for block in re.split(r'\n\s*\n', text):
        fields = {}
        last = None
        for line in block.split('\n'):
            if not line.strip():
                continue
            if line[0].isspace() and last:
                fields[last] += " " + line.strip()
                continue
            if ':' in line:
                last, _, value = line.partition(':')
                fields[last] = value.strip()
        if "Files" in fields and "License" in fields:
            paragraphs.append((fields["Files"].split(), fields["License"].split('\n')[0].strip()))
    return paragraphs


def dep5_license(paragraphs, relpath):
    found = None
    for patterns, lic in paragraphs:
        for p in patterns:
            if fnmatch.fnmatchcase(relpath, p):
                found = lic
    return found


def main():
    parser = argparse.ArgumentParser(description="Generate an SPDX 3.0.1 SBOM of a ChibiOS firmware build")
    parser.add_argument("--board", required=True)
    parser.add_argument("--program", required=True, help="e.g. arducopter")
    parser.add_argument("--srcroot", default=os.path.realpath(os.path.join(os.path.dirname(__file__), "..", "..")))
    parser.add_argument("--build-dir", help="default: <srcroot>/build/<board>")
    parser.add_argument("--map", help="default: <build-dir>/unpatched/<program>.map")
    parser.add_argument("--download-url-base", help="URL of the directory the firmware files are published in")
    parser.add_argument("--release-file", action="append",
                        help="PATH[=PUBLISHED_NAME] of a published file; may be repeated (default: bin/<program>.*)")
    parser.add_argument("--release-suffix", action="append", help="suffixes of published files in bin/")
    parser.add_argument("--include-elf", action="store_true", help="also list bin/<program> as <program>.elf")
    parser.add_argument("--output", "-o", help="default: <build-dir>/bin/<program>.spdx3.json")
    parser.add_argument("--output-name", help="published name of the SBOM (default <program>.spdx3.json)")
    parser.add_argument("--timestamp", help="creation time (default: SOURCE_DATE_EPOCH or now), YYYY-MM-DDTHH:MM:SSZ")
    parser.add_argument("--strict", action="store_true", help="fail on unassigned objects or unreviewed licences")
    parser.add_argument("--report", action="store_true", help="print a summary of the components")
    args = parser.parse_args()

    gen = Generator(args)
    try:
        gen.analyse()
        gen.check_headers()
        doc = gen.build_document()
    except SbomError as e:
        print("generate_sbom: error: %s" % e, file=sys.stderr)
        return 1
    output = args.output or os.path.join(gen.builddir, "bin", args.program + ".spdx3.json")
    with open(output, "w") as f:
        json.dump(doc, f, indent=1, sort_keys=False)
        f.write("\n")
    if args.report:
        print(gen.report())
    print("generate_sbom: wrote %s" % output)
    if args.strict and gen.problems:
        print("generate_sbom: %u problem(s), failing because of --strict" % len(gen.problems), file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
