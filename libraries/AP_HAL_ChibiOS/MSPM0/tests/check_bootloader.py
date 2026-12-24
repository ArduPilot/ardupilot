# SPDX-License-Identifier: GPL-3.0-or-later
"""Build the DroneCAN loader with a simulated peer and flash."""
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import build_firmware as fw

hal = fw.HAL_DIR
build = fw.ROOT / 'build-native' / fw.BOARD
tests = build / 'tests'
tests.mkdir(exist_ok=True)
dsdl = build / 'modules/DroneCAN/libcanard/dsdlc_generated'
hwdef = fw.BootloaderHWDef(hwdef=[str(hal / 'hwdef' / fw.BOARD / 'hwdef-bl.dat')])
hwdef.process_hwdefs()
flags = ['-I' + str(hal), *fw.canard_flags(dsdl), *hwdef.compiler_defines()]
objects = []
for source in [hal / 'bootloader/node.c', hal / 'ImageUpdate.c', *fw.canard_sources(dsdl)]:
    obj = tests / (Path(source).name + '.o')
    subprocess.run(['cc', '-std=gnu11', *flags, '-c', source, '-o', obj], check=True)
    objects.append(obj)
exe = tests / 'bootloader-node'
subprocess.run(['c++', '-std=c++17', *flags, hal / 'tests/bootloader_node_host.cpp',
                *objects, '-o', exe], check=True)
subprocess.run([exe], check=True)
