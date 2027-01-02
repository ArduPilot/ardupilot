#!/usr/bin/env python3
"""Bundle the MSPM0G3519 AP_Periph firmware and staged update image.

AP_FLAKE8_CLEAN
"""

import argparse
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import zlib

HAL_DIR = Path(__file__).resolve().parent
ROOT = HAL_DIR.parents[2]
BOARD = 'LP-MSPM0G3519-periph-ChibiOS'
IMAGE_PREFIX = 'MSPM0G3519_Native_ChibiOS_DroneCAN_GPS_Compass'

sys.path.insert(0, str(ROOT / 'libraries/AP_HAL/hwdef/scripts'))
from hwdef import HWDef  # noqa: E402


class BootloaderHWDef(HWDef):
    '''Keep the define lines so they can be passed to the compiler.'''
    def __init__(self, *args, **kwargs):
        self.define_lines = []
        super().__init__(*args, **kwargs)

    def process_line(self, line, depth, a=None):
        if line.startswith('define '):
            self.define_lines.append(line)
        super().process_line(line, depth, a)

    def compiler_defines(self):
        flags = []
        for line in self.define_lines:
            parts = line.split(None, 2)
            flags.append(f'-D{parts[1]}' if len(parts) == 2 else f'-D{parts[1]}={parts[2].strip()}')
        return flags


def command(*args):
    subprocess.run(args, check=True)


def layout():
    source = (HAL_DIR / 'FlashLayout.h').read_text()
    values = re.findall(r'#define\s+MSPM0_(\w+)\s+(0x[0-9A-Fa-f]+)U', source)
    return {key: int(value, 16) for key, value in values}


def vector_check(data, origin, limit, stack):
    if len(data) < 192 or len(data) > limit:
        raise ValueError(f'Invalid image size {len(data)} for origin 0x{origin:X}')
    startup_sp, startup_pc = struct.unpack_from('<II', data)
    if startup_sp != stack or not startup_pc & 1 or not origin + 192 <= (startup_pc & ~1) < origin + len(data):
        raise ValueError(f'Invalid vector table for origin 0x{origin:X}')


APP_DESCRIPTOR_SIG = bytes([0x40, 0xa2, 0xe4, 0xf1, 0x64, 0x68, 0x91, 0x06])
APP_DESCRIPTOR_BODY = 16  # image_crc1, image_crc2, image_size, git_hash


def ardupilot_crc32(data):
    # Matches Tools/scripts/uploader.py crc32() and crc32_small(0, ...) on target:
    # reflected CRC-32 starting at zero with no final inversion.
    return ~zlib.crc32(data, 0xFFFFFFFF) & 0xFFFFFFFF


def find_app_descriptor(image):
    marker = APP_DESCRIPTOR_SIG + bytes(APP_DESCRIPTOR_BODY)
    offset = image.find(marker)
    if offset == -1 or image.find(marker, offset + 1) != -1:
        raise ValueError('Expected exactly one unpatched APP_DESCRIPTOR')
    return offset + len(APP_DESCRIPTOR_SIG)


def git_hash(build_dir):
    # Use the hash the build itself recorded, as waf does for ChibiOS boards.
    version = (build_dir / 'ap_version.h').read_text()
    match = re.search(r'#define\s+GIT_VERSION\s+"([0-9a-fA-F]+)"', version)
    if match is None:
        raise ValueError('GIT_VERSION missing from ap_version.h')
    return int(match.group(1), 16)


def descriptor_body(image, offset, githash):
    # Same layout as set_app_descriptor in Tools/ardupilotwaf/chibios.py: crc1 covers
    # the image before the body, crc2 the image after it. extf_image_size follows
    # version_major, version_minor and board_id and is zero without external flash.
    struct.pack_into('<I', image, offset + APP_DESCRIPTOR_BODY + 4, 0)
    crc1 = ardupilot_crc32(image[:offset])
    crc2 = ardupilot_crc32(image[offset + APP_DESCRIPTOR_BODY:])
    return struct.pack('<IIII', crc1, crc2, len(image), githash)


def patch_app_descriptor(app, elf_path, out, githash):
    image = bytearray(app)
    offset = find_app_descriptor(image)
    body = descriptor_body(image, offset, githash)
    image[offset:offset + APP_DESCRIPTOR_BODY] = body

    # Patched ELF for SWD loading and debugging, identical in flash to the images.
    elf = bytearray(elf_path.read_bytes())
    elf_offset = find_app_descriptor(elf)
    elf[elf_offset:elf_offset + APP_DESCRIPTOR_BODY] = body
    struct.pack_into('<I', elf, elf_offset + APP_DESCRIPTOR_BODY + 4, 0)
    (out / 'AP_Periph.elf').write_bytes(elf)
    crc1, crc2 = struct.unpack_from('<II', body)
    print(f'APP_DESCRIPTOR crc {crc1:08x}{crc2:08x}, size {len(image):,}, git {githash:08x}')
    return bytes(image)


def ihex_record(address, record_type, data):
    record = struct.pack('>BHB', len(data), address, record_type) + data
    return ':' + (record + bytes([-sum(record) & 0xFF])).hex().upper()


def write_hex(path, segments):
    lines = []
    block = None
    for address, payload in segments:
        for offset in range(0, len(payload), 16):
            position = address + offset
            upper = position >> 16
            if block != upper:
                lines.append(ihex_record(0, 4, upper.to_bytes(2, 'big')))
                block = upper
            lines.append(ihex_record(position & 0xFFFF, 0, payload[offset:offset + 16]))
    lines.append(ihex_record(0, 1, b''))
    path.write_text('\n'.join(lines) + '\n', encoding='ascii')


def bootloader_load_segments(script):
    # The TI startup copies both .ramfunc and .data from flash into SRAM.
    # Give them separate load segments so executable code and writable data
    # keep distinct ELF permissions without changing their load/run addresses.
    segments = {
        'flash': ('5', ('REGION_TEXT', 'REGION_PREINIT_ARRAY', 'REGION_INIT_ARRAY',
                        'REGION_FINI_ARRAY', 'REGION_ARM_EXIDX', 'REGION_ARM_EXTAB')),
        'ram_code': ('5', ('REGION_TEXT_RAM',)),
        'ram_data': ('6', ('REGION_DATA',)),
        'ram_zero': ('6', ('REGION_BSS', 'REGION_TRIMTABLE', 'REGION_NOINIT',
                           'REGION_HEAP', 'REGION_STACK')),
        'bcr_config': ('4', ('BCR_CONFIG',)),
        'bsl_config': ('4', ('BSL_CONFIG',)),
        'data_bank': ('4', ('DATA',)),
    }
    region_segments = {region: segment for segment, (_, regions) in segments.items()
                       for region in regions}
    phdrs = '\n'.join(f'    {name} PT_LOAD FLAGS({flags});'
                      for name, (flags, _) in segments.items())
    if script.count('\nSECTIONS\n') != 1:
        raise ValueError('Unexpected TI SDK bootloader SECTIONS declaration')
    script = script.replace('\nSECTIONS\n', f'\nPHDRS\n{{\n{phdrs}\n}}\n\nSECTIONS\n')

    def assign_segment(match):
        region = match.group(1)
        # The vector table reservation is NOLOAD and precedes initialized SRAM.
        if region == 'REGION_DATA' and 'AT' not in match.group(0):
            return match.group(0) + ' :NONE'
        return match.group(0) + ' :' + region_segments[region]

    return re.sub(r'^[ \t]*} > (\w+)(?: AT> \w+)?(?=\n)', assign_segment, script, flags=re.MULTILINE)


CANARD_DIR = ROOT / 'modules/DroneCAN/libcanard'
# DSDL types the bootloader node uses. waf generates them when building AP_Periph.
BOOTLOADER_DSDL = (
    'uavcan.protocol.NodeStatus',
    'uavcan.protocol.GetNodeInfo_req', 'uavcan.protocol.GetNodeInfo_res',
    'uavcan.protocol.RestartNode_req', 'uavcan.protocol.RestartNode_res',
    'uavcan.protocol.dynamic_node_id.Allocation',
    'uavcan.protocol.file.BeginFirmwareUpdate_req', 'uavcan.protocol.file.BeginFirmwareUpdate_res',
    'uavcan.protocol.file.Read_req', 'uavcan.protocol.file.Read_res',
)


def canard_flags(dsdl):
    return ['-I' + str(CANARD_DIR), '-I' + str(dsdl / 'include'),
            '-DCANARD_ENABLE_CANFD=0', '-DCANARD_MULTI_IFACE=0',
            '-DCANARD_ENABLE_TAO_OPTION=1', '-DCANARD_ENABLE_DEADLINE=0']


def canard_sources(dsdl):
    sources = [CANARD_DIR / 'canard.c'] + [dsdl / 'src' / (name + '.c') for name in BOOTLOADER_DSDL]
    missing = [str(path) for path in sources if not path.is_file()]
    if missing:
        raise ValueError('Build AP_Periph with waf first; missing ' + ', '.join(missing))
    return [str(path) for path in sources]


def build_bootloader(sdk, out, limits, dsdl):
    definition = HAL_DIR / 'hwdef' / BOARD / 'hwdef-bl.dat'
    hwdef = BootloaderHWDef(hwdef=[str(definition)])
    hwdef.process_hwdefs()
    settings = hwdef.env_vars
    boot_origin = int(settings['FLASH_RESERVE_START_KB'], 0) * 1024
    app_origin = int(settings['FLASH_BOOTLOADER_LOAD_KB'], 0) * 1024
    flash_size = int(settings['FLASH_SIZE_KB'], 0) * 1024
    boot_size = app_origin - boot_origin
    if (boot_origin != 0 or boot_size != limits['BOOT_LIMIT'] or
            app_origin != limits['APP_START'] or flash_size != limits['FLASH_END']):
        raise ValueError(f'{definition.name} flash settings disagree with FlashLayout.h')

    src = sdk / 'source'
    device = src / 'ti/devices/msp/m0p'
    sdk_linker = device / 'linker_files/gcc' / settings['MSPM0_SDK_LINKER']
    script = sdk_linker.read_text()
    original = f'LENGTH = 0x{flash_size:08X}'
    if script.count(original) != 1:
        raise ValueError('Unexpected TI SDK bootloader flash layout')
    script = script.replace(original, f'LENGTH = 0x{boot_size:08X}')
    script = re.sub(r'\.TrimTable\s*:', '.TrimTable (NOLOAD) :', script)
    linker = out / 'bootloader.lds'
    linker.write_text(bootloader_load_segments(script))

    startup = device / 'startup_system_files/gcc' / settings['MSPM0_SDK_STARTUP']
    driverlib = src / 'ti/driverlib/lib/gcc/m0p/mspm0gx51x/driverlib.a'
    elf = out / 'bootloader.elf'
    command('arm-none-eabi-gcc', '-std=gnu11', '-mcpu=cortex-m0plus', '-mthumb',
            '-mfloat-abi=soft', '-Os', '-ffunction-sections', '-fdata-sections',
            f'-D__{settings["MSPM0_MCU"]}__', *hwdef.compiler_defines(), '-I' + str(HAL_DIR), '-I' + str(src),
            '-I' + str(src / 'third_party/CMSIS/Core/Include'),
            '-I' + str(HAL_DIR / 'bootloader'), *canard_flags(dsdl),
            '-nostartfiles', '--specs=nano.specs', '--specs=nosys.specs', '-T' + str(linker),
            '-Wl,--gc-sections,--error-rwx-segments,-e,Reset_Handler,-Map,' + str(out / 'bootloader.map'),
            str(startup), *[str(HAL_DIR / 'bootloader' / name) for name in ('main.c', 'node.c', 'mcan.c')],
            str(HAL_DIR / 'FlashOps.c'), str(HAL_DIR / 'ImageUpdate.c'), *canard_sources(dsdl),
            str(driverlib), '-o', str(elf))
    binary = out / 'bootloader.bin'
    command('arm-none-eabi-objcopy', '-O', 'binary', str(elf), str(binary))
    return binary.read_bytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk', type=Path, default=os.getenv('MSPM0_SDK'))
    parser.add_argument('--app', type=Path, default=ROOT / 'build' / BOARD / 'bin/AP_Periph')
    parser.add_argument('--out', type=Path, default=ROOT / 'build' / BOARD / 'firmware')
    args = parser.parse_args()
    if args.sdk is None:
        parser.error('Set MSPM0_SDK or pass --sdk')

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    limits = layout()
    dsdl = args.app.resolve().parents[1] / 'modules/DroneCAN/libcanard/dsdlc_generated'
    boot = build_bootloader(args.sdk.resolve(), out, limits, dsdl)
    app_binary = out / 'application.bin'
    command('arm-none-eabi-objcopy', '-O', 'binary', str(args.app), str(app_binary))
    app = patch_app_descriptor(app_binary.read_bytes(), args.app, out, git_hash(args.app.parents[1]))
    app_binary.write_bytes(app)
    vector_check(boot, 0, limits['BOOT_LIMIT'], limits['APP_STACK_TOP'])
    vector_check(app, limits['APP_START'], limits['APP_CAPACITY'], limits['APP_STACK_TOP'])
    header = struct.pack('<IIII', len(app), zlib.crc32(app), limits['APP_START'], limits['IMAGE_MAGIC'])

    segments = [(0, boot), (limits['APP_START'], app), (limits['ACTIVE_MANIFEST'], header)]
    write_hex(out / (IMAGE_PREFIX + '_Factory.hex'), segments)
    write_hex(out / 'AP_Periph_with_bl.hex', segments)

    factory = bytearray(b'\xff' * (limits['ACTIVE_MANIFEST'] + len(header)))
    for start, data in segments:
        factory[start:start + len(data)] = data
    (out / (IMAGE_PREFIX + '_Factory.bin')).write_bytes(factory)
    (out / (IMAGE_PREFIX + '_Update.m0fw')).write_bytes(header + app)
    print(f'Bootloader {len(boot):,} bytes, application {len(app):,} bytes. Images in {out}')


if __name__ == '__main__':
    main()
