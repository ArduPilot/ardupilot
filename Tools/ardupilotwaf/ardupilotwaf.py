# encoding: utf-8

# flake8: noqa

from waflib import Build, ConfigSet, Configure, Context, Errors, Logs, Options, Utils, Task
from waflib.Configure import conf
from waflib.Scripting import run_command
from waflib.TaskGen import before_method, after_method, feature
import os.path, os
from pathlib import Path
from collections import OrderedDict
import re
import subprocess
import sys

SOURCE_EXTS = [
    '*.S',
    '*.c',
    '*.cpp',
]

COMMON_VEHICLE_DEPENDENT_CAN_LIBRARIES = [
    'AP_CANManager',
    'AP_KDECAN',
    'AP_PiccoloCAN',
    'AP_PiccoloCAN/piccolo_protocol',
]

COMMON_VEHICLE_DEPENDENT_LIBRARIES = [
    'AP_AccelCal',
    'AP_ADC',
    'AP_AHRS',
    'AP_Airspeed',
    'AP_Baro',
    'AP_BattMonitor',
    'AP_BoardConfig',
    'AP_Camera',
    'AP_Common',
    'AP_Compass',
    'AP_Declination',
    'AP_GPS',
    'AP_GSOF',
    'AP_HAL',
    'AP_HAL_Empty',
    'AP_DDS',
    'AP_InertialSensor',
    'AP_Math',
    'AP_Mission',
    'AP_DAL',
    'AP_NavEKF',
    'AP_NavEKF2',
    'AP_NavEKF3',
    'AP_Notify',
    'AP_OpticalFlow',
    'AP_Param',
    'AP_Rally',
    'AP_LightWareSerial',
    'AP_RangeFinder',
    'AP_Scheduler',
    'AP_SerialManager',
    'AP_Terrain',
    'AP_Vehicle',
    'AP_InternalError',
    'AP_Logger',
    'Filter',
    'GCS_MAVLink',
    'RC_Channel',
    'SRV_Channel',
    'StorageManager',
    'AP_Tuning',
    'AP_RPM',
    'AP_RSSI',
    'AP_Mount',
    'AP_Button',
    'AP_ICEngine',
    'AP_Networking',
    'AP_Frsky_Telem',
    'AP_IBus_Telem',
    'AP_FlashStorage',
    'AP_Relay',
    'AP_ServoRelayEvents',
    'AP_Volz_Protocol',
    'AP_SBusOut',
    'AP_IOMCU',
    'AP_Parachute',
    'AP_RAMTRON',
    'AP_RCProtocol',
    'AP_Radio',
    'AP_TempCalibration',
    'AP_VisualOdom',
    'AP_BLHeli',
    'AP_ROMFS',
    'AP_Proximity',
    'AP_Gripper',
    'AP_RTC',
    'AC_Sprayer',
    'AC_Fence',
    'AC_Avoidance',
    'AP_LandingGear',
    'AP_RobotisServo',
    'AP_NMEA_Output',
    'AP_OSD',
    'AP_Filesystem',
    'AP_ADSB',
    'AP_ADSB/sagetech-sdk',
    'AC_PID',
    'AP_SerialLED',
    'AP_EFI',
    'AP_Hott_Telem',
    'AP_ESC_Telem',
    'AP_Servo_Telem',
    'AP_Stats',
    'AP_GyroFFT',
    'AP_RCTelemetry',
    'AP_Generator',
    'AP_MSP',
    'AP_OLC',
    'AP_WheelEncoder',
    'AP_ExternalAHRS',
    'AP_VideoTX',
    'AP_FETtecOneWire',
    'AP_TemperatureSensor',
    'AP_Torqeedo',
    'AP_CustomRotations',
    'AP_AIS',
    'AP_OpenDroneID',
    'AP_CheckFirmware',
    'AP_ExternalControl',
    'AP_JSON',
    'AP_Beacon',
    'AP_Arming',
    'AP_RCMapper',
    'AP_MultiHeap',
    'AP_Follow',
    'AP_GroundEffect',
]

def get_legacy_defines(sketch_name, build_type=None):
    # build_type lets one sketch directory produce more than one
    # vehicle type; heli is built from ArduCopter as APM_BUILD_Heli
    if build_type is None:
        build_type = sketch_name
    return [
        'APM_BUILD_DIRECTORY=APM_BUILD_' + build_type,
        'AP_BUILD_TARGET_NAME="' + sketch_name + '"',
    ]

def set_double_precision_flags(flags):
    # set up flags for double precision files:
    # * remove all single precision constant flags
    # * set define to allow double precision math in AP headers

    flags = flags[:] # copy the list to avoid affecting other builds

    # remove GCC and clang single precision constant flags
    for opt in ('-fsingle-precision-constant', '-cl-single-precision-constant'):
        while True: # might have multiple copies from different sources
            try:
                flags.remove(opt)
            except ValueError:
                break
    flags.append("-DAP_MATH_ALLOW_DOUBLE_FUNCTIONS=1")

    return flags

IGNORED_AP_LIBRARIES = [
    'doc',
    'AP_Scripting', # this gets explicitly included when it is needed and should otherwise never be globbed in
]


def ap_autoconfigure(execute_method):
    """
    Decorator that enables context commands to run *configure* as needed.
    """
    def execute(self):
        """
        Wraps :py:func:`waflib.Context.Context.execute` on the context class
        """
        if 'tools/' in self.targets:
            raise Errors.WafError('\"tools\" name has been replaced with \"tool\" for build please use that!')
        if not Configure.autoconfig:
            return execute_method(self)

        # Disable autoconfig so waf's version doesn't run (and don't end up on loop of bad configure)
        Configure.autoconfig = False

        if self.variant == '':
            raise Errors.WafError('The project is badly configured: run "waf configure" again!')

        env = ConfigSet.ConfigSet()
        do_config = False

        try:
            p = os.path.join(Context.out_dir, Build.CACHE_DIR, self.variant + Build.CACHE_SUFFIX)
            env.load(p)
        except EnvironmentError:
            raise Errors.WafError('The project is not configured for board {0}: run "waf configure --board {0} [...]" first!'.format(self.variant))

        lock_env = ConfigSet.ConfigSet()

        try:
            lock_env.load(os.path.join(Context.top_dir, Options.lockfile))
        except EnvironmentError:
            Logs.warn('Configuring the project')
            do_config = True
        else:
            if lock_env.run_dir != Context.run_dir:
                do_config = True
            else:
                h = 0

                for f in env.CONFIGURE_FILES:
                    try:
                        h = Utils.h_list((h, Utils.readf(f, 'rb')))
                    except EnvironmentError:
                        do_config = True
                        break
                else:
                    do_config = h != env.CONFIGURE_HASH

        if do_config:
            cmd = lock_env.config_cmd or 'configure'
            tmp = Options.options.__dict__

            if env.OPTIONS and sorted(env.OPTIONS.keys()) == sorted(tmp.keys()):
                Options.options.__dict__ = env.OPTIONS
            else:
                raise Errors.WafError('The project configure options have changed: run "waf configure" again!')

            try:
                run_command(cmd)
            finally:
                Options.options.__dict__ = tmp

            run_command(self.cmd)
        else:
            return execute_method(self)

    return execute

def ap_configure_post_recurse():
    post_recurse_orig = Configure.ConfigurationContext.post_recurse

    def post_recurse(self, node):
        post_recurse_orig(self, node)

        self.all_envs[self.variant].CONFIGURE_FILES = self.files
        self.all_envs[self.variant].CONFIGURE_HASH = self.hash

    return post_recurse

@conf
def ap_get_all_libraries(bld):
    if bld.env.BOOTLOADER:
        # we don't need the full set of libraries for the bootloader build
        return ['AP_HAL']
    libraries = []
    for lib_node in bld.srcnode.ant_glob('libraries/*', dir=True, src=False):
        name = lib_node.name
        if name in IGNORED_AP_LIBRARIES:
            continue
        if name.startswith('AP_HAL'):
            continue
        if name == 'SITL':
            continue
        libraries.append(name)
    libraries.extend(['AP_HAL', 'AP_HAL_Empty'])
    libraries.append('AP_PiccoloCAN/piccolo_protocol')
    return libraries

@conf
def ap_common_vehicle_libraries(bld):
    '''
    return the libraries every vehicle uses, plus the CAN ones when the
    board has CAN. The list is a copy, so callers can extend it.
    '''
    libraries = list(COMMON_VEHICLE_DEPENDENT_LIBRARIES)

    if bld.env.with_can or bld.env.HAL_NUM_CAN_IFACES:
        libraries.extend(COMMON_VEHICLE_DEPENDENT_CAN_LIBRARIES)

    return libraries

_grouped_programs = {}


class upload_fw_blueos(Task.Task):
    always_run = True
    def run(self):
        # this is rarely used, so we import requests here to avoid the overhead
        import requests
        binary_path = self.inputs[0].abspath()
        # check if .apj file exists for chibios builds
        if Path(binary_path + ".apj").exists():
            binary_path = binary_path + ".apj"
        bld = self.generator.bld
        board = bld.bldnode.name.capitalize()
        print(f"Uploading {binary_path} to BlueOS at {bld.options.upload_blueos} for board {board}")
        url = f'{bld.options.upload_blueos}/ardupilot-manager/v1.0/install_firmware_from_file?board_name={board}'
        with open(binary_path, 'rb') as f:
            response = requests.post(url, files={'binary': f}, verify=False)
        if response.status_code != 200:
            raise Errors.WafError(f"Failed to upload firmware to BlueOS: {response.status_code}: {response.text}")
        print("Upload complete")

    def keyword(self):
          return "Uploading to BlueOS"

def _cygwin_path(path, mode):
    if not sys.platform.startswith('cygwin'):
        return path
    return subprocess.check_output(['cygpath', mode, path], text=True).strip()

def host_path(path):
    '''path reported by the toolchain, as seen by Cygwin Python'''
    return _cygwin_path(path, '-u')

def tool_path(path):
    '''path to pass to the toolchain, which is a native Windows build on Cygwin'''
    return _cygwin_path(path, '-m')

# a Windows path in a linker map, which may contain spaces
_MAP_DRIVE_PATH = re.compile(r'(?<!\S)[A-Za-z]:[\\/]')

def _map_archive(line, end):
    '''archive path ending at end in a linker map line'''
    start = line.rfind(' ', 0, end) + 1
    drives = list(_MAP_DRIVE_PATH.finditer(line, 0, end))
    if drives and drives[-1].start() < start:
        start = drives[-1].start()
    return line[start:end]

class check_elf_symbols(Task.Task):
    # Recheck an unchanged binary when the symbol policy or inspection tool changes.
    vars = ['SYMBOLS_BLACKLIST', 'CHECK_MALLOC_WRAPPING', 'CHECK_SYMBOLS',
            'vehicle_binary', 'ALLOW_NONFLIGHT_SYMBOLS', 'SIM_ENABLED',
            'LINKFLAGS', 'DEST_OS', 'NM',
            'PICOLIBC', 'PICOLIBC_LIB', 'PICOLIBC_MAP_PATH', 'PICOLIBC_MODE', 'NEWLIB_LIBM',
            'PICOLIBC_STDCXX',
            'TOOLCHAIN']
    color='CYAN'
    def keyword(self):
        return "checking symbols"

    def run(self):
        '''
        check allocator wrapping and disallowed symbols in the linked binary
        '''
        elfpath = self.inputs[0].abspath()

        # Allocator/wrapper checks also apply to simulator builds and must not
        # depend on the optional C++ exception/new checking.
        check_cxx = self.env.CHECK_SYMBOLS and self.env.vehicle_binary and not self.env.SIM_ENABLED
        check_malloc = self.env.CHECK_MALLOC_WRAPPING and self.env.vehicle_binary
        check_blacklist = (self.env.SYMBOLS_BLACKLIST and self.env.vehicle_binary and
                           not self.env.ALLOW_NONFLIGHT_SYMBOLS and not self.env.SIM_ENABLED)
        check_picolibc = self.env.PICOLIBC and self.env.TOOLCHAIN != 'emscripten'
        if not (check_cxx or check_malloc or check_blacklist or check_picolibc):
            return

        nmout = subprocess.check_output(self.env.NM + ['-C', elfpath], text=True)
        symbols = []
        for line in nmout.splitlines():
            fields = line.split(None, 2)
            if len(fields) == 3:
                # Defined symbols: address, type, name (possibly demangled).
                symbols.append((fields[2], fields[1]))
            elif len(fields) == 2:
                # Undefined symbols have no address.
                symbols.append((fields[1], fields[0]))

        # --wrap only redirects undefined references. Calls resolved within a
        # libc object can bypass it, so reject the original symbols as well.
        for symbol, symbol_type in symbols:
            # Local data cannot satisfy a reference to a libc function. Keep
            # checking global symbols, code and undefined/weak references.
            if symbol_type in ('b', 'd', 'g', 'r', 's'):
                continue
            name = symbol.split('@', 1)[0].split('.', 1)[0]
            if check_blacklist and name in self.env.SYMBOLS_BLACKLIST:
                raise Errors.WafError("Disallowed unwrapped symbol in %s: %s" % (elfpath, symbol))

        if self.env.PICOLIBC_MODE == 'chibios':
            map_path = self.env.PICOLIBC_MAP_PATH
            if not map_path:
                map_path = os.path.join(os.path.dirname(os.path.dirname(elfpath)), 'Linker.map')
            with open(map_path, 'r', encoding='utf-8', errors='replace') as map_file:
                map_contents = map_file.read()
            picolibc_archive = os.path.realpath(self.env.PICOLIBC_LIB)
            forbidden_archives = ['libc_nano.a', 'libm_nano.a', 'libnosys.a']
            if self.env.PICOLIBC_STDCXX != 'stdc++':
                forbidden_archives.append('libstdc++.a')
            for archive in forbidden_archives:
                # Linker scripts name archives in section patterns. An archive
                # contributed code only when the map names one of its members.
                if archive + '(' in map_contents:
                    raise Errors.WafError("Forbidden toolchain archive in %s: %s" % (map_path, archive))
            found_picolibc = False
            archive_paths = {}

            def archive_path(line, end):
                archive = _map_archive(line, end)
                if archive not in archive_paths:
                    archive_paths[archive] = os.path.realpath(host_path(archive))
                return archive_paths[archive]

            for line in map_contents.splitlines():
                libm_start = line.find('libm.a(')
                if libm_start != -1:
                    archive = archive_path(line, libm_start + len('libm.a'))
                    if not self.env.NEWLIB_LIBM or archive != os.path.realpath(self.env.NEWLIB_LIBM):
                        raise Errors.WafError("Unexpected libm archive in %s: %s" % (map_path, archive))
                libc_start = line.find('libc.a(')
                if libc_start == -1:
                    continue
                archive = archive_path(line, libc_start + len('libc.a'))
                if archive != picolibc_archive:
                    raise Errors.WafError("Unexpected libc archive in %s: %s" % (map_path, archive))
                found_picolibc = True
            if not found_picolibc:
                raise Errors.WafError("Picolibc archive missing from %s" % map_path)

        defined_functions = {name for name, kind in symbols if kind in ('T', 't')}
        if self.env.PICOLIBC_MODE == 'sitl' and check_picolibc:
            symbol_prefix = '_' if self.env.DEST_OS == 'darwin' else ''
            parser_pairs = {
                'atof': 'ap_picolibc_atof',
                'strtod': 'ap_picolibc_strtod',
                'strtof': 'ap_picolibc_strtof',
            }
            names = {name.split('@', 1)[0] for name, _ in symbols}
            required = set()
            for public, implementation in parser_pairs.items():
                # key this on the public symbol: picolibc's atof calls its
                # strtod, so that implementation can arrive while the public
                # alias, which nothing referenced, was dropped by the linker
                public_name = symbol_prefix + public
                if public_name in names:
                    required.update({public_name, symbol_prefix + implementation})
            missing = required - defined_functions
            if missing:
                raise Errors.WafError("Missing Picolibc SITL symbols in %s: %s" %
                                      (elfpath, ', '.join(sorted(missing))))
        if check_malloc and self.env.DEST_OS == 'darwin':
            # no --wrap on Darwin; AP_Common defines malloc in the executable
            if '_malloc' not in defined_functions:
                raise Errors.WafError("Missing defined zero-filling malloc in %s" % elfpath)
        elif check_malloc:
            # The wrapper may remain in the binary even if --wrap was lost.
            # Check both the link option and its definition, not just its name.
            flags = [part for flag in self.env.LINKFLAGS for part in flag.split(',')
                     if part not in ('-Wl', '-Xlinker')]
            wrapped = '--wrap=malloc' in flags or any(
                flags[i:i+2] == ['--wrap', 'malloc'] for i in range(len(flags)-1))
            if not wrapped:
                raise Errors.WafError("Missing malloc wrapping in %s: the zero-filling allocator requires --wrap=malloc." % elfpath)
            # a binary that never calls malloc doesn't pull in the wrapper
            names = {symbol.split('@', 1)[0] for symbol, _ in symbols}
            uses_malloc = 'malloc' in names or '__wrap_malloc' in names
            if uses_malloc and '__wrap_malloc' not in defined_functions:
                raise Errors.WafError("Missing defined zero-filling __wrap_malloc in %s" % elfpath)

        cxx_blacklist = []
        if (self.env.PICOLIBC_MODE == 'chibios' and
                self.env.vehicle_binary and not self.env.ALLOW_NONFLIGHT_SYMBOLS and
                not self.env.SIM_ENABLED):
            # libstdc++ error helpers end in abort and may pull newlib
            # diagnostics into an otherwise Picolibc-only binary.
            cxx_blacklist.append('std::__throw_')
        if check_cxx:
            # Reject throwing new overloads while allowing std::nothrow.
            cxx_blacklist += ['operator new[](unsigned int)',
                              'operator new[](unsigned long)',
                              'operator new(unsigned int)',
                              'operator new(unsigned long)',
                              'operator new[](unsigned int, std::align_val_t)',
                              'operator new[](unsigned long, std::align_val_t)',
                              'operator new(unsigned int, std::align_val_t)',
                              'operator new(unsigned long, std::align_val_t)',
                              ]
        # Prefix/substring matching covers every __throw helper supplied by
        # current or future libstdc++ versions.
        for symbol in cxx_blacklist:
            if symbol in nmout:
                raise Errors.WafError("Disallowed symbol in %s: %s" % (elfpath, symbol))

@feature('post_link')
@after_method('process_source')
def post_link(self):
    '''
    setup tasks to run after link stage
    '''
    link_output = self.link_task.outputs[0]

    map_path = None
    if self.env.BOARD_CLASS == 'ChibiOS':
        map_path = link_output.abspath() + '.map'
        map_prefix = '-Wl,-Map,Linker.map,'
        self.link_task.env = self.link_task.env.derive()
        self.link_task.env.LINKFLAGS = [
            flag.replace(map_prefix, '-Wl,-Map,%s,' % tool_path(map_path))
            for flag in self.link_task.env.LINKFLAGS
        ]

    check_elf_task = self.create_task('check_elf_symbols', src=link_output)
    if map_path is not None:
        check_elf_task.env = check_elf_task.env.derive()
        check_elf_task.env.PICOLIBC_MAP_PATH = map_path
    check_elf_task.set_run_after(self.link_task)
    if self.bld.options.upload_blueos and self.env["BOARD_CLASS"] == "LINUX":
        _upload_task = self.create_task('upload_fw_blueos', src=link_output)
        _upload_task.set_run_after(self.link_task)

class param_metadata(Task.Task):
    '''run param_parse.py for the vehicle and embed its compressed JSON in AP_ROMFS'''
    color = 'BLUE'
    vars = ['PYTHON', 'ROMFS_UNCOMPRESSED', 'PARAM_METADATA', 'PARAM_METADATA_FILTER', 'PARAM_METADATA_KEEP']

    def keyword(self):
        return 'Generating'

    def __str__(self):
        return self.outputs[1].path_from(self.generator.bld.bldnode)

    def run(self):
        import embed
        param_parse = self.generator.bld.srcnode.find_node('Tools/autotest/param_metadata/param_parse.py')
        cpp, compressed = self.outputs
        filtering = bool(self.env.PARAM_METADATA_FILTER)
        cmd = self.env.PYTHON + [param_parse.abspath(), '--vehicle', self.generator.path.name, '--format', 'json']
        if self.env.PARAM_METADATA == 'xz' and not filtering:
            cmd += ['--compress']
        # param_parse.py writes apm.pdef.json (and apm.pdef.json.xz with
        # --compress) into its working directory, and returns the number of
        # documentation errors
        ret = self.exec_command(cmd, cwd=compressed.parent.abspath())
        if ret:
            return ret
        if self.env.PARAM_METADATA == 'gz' or filtering:
            import json
            with open(compressed.parent.find_node('apm.pdef.json').abspath()) as f:
                pdef = json.load(f)
            if filtering:
                pdef = self.filter(pdef)
            # minified, and with no timestamp so builds are reproducible.
            # Browsers decompress gzip natively, xz they cannot
            minified = json.dumps(pdef, separators=(',', ':'), sort_keys=True).encode()
            with open(compressed.abspath(), 'wb') as f:
                if self.env.PARAM_METADATA == 'gz':
                    import gzip
                    f.write(gzip.compress(minified, compresslevel=9, mtime=0))
                else:
                    import lzma
                    f.write(lzma.compress(minified, preset=9 | lzma.PRESET_EXTREME))
        name = 'param/' + compressed.name
        with open(cpp.abspath(), 'wb') as out:
            embed.write_encode(out, '#include <AP_Common/AP_Common.h>\n#include <AP_ROMFS/AP_ROMFS.h>\n\n')
            crc, size = embed.embed_file(out, compressed.abspath(), 0, name, self.env.ROMFS_UNCOMPRESSED)
            embed.write_encode(out, f'''const AP_ROMFS::embedded_file *AP_ROMFS::vehicle_files(uint16_t &count)
{{
    static const embedded_file file {{ "{name}", sizeof(ap_romfs_0), {size}, {crc}, ap_romfs_0 }};
    count = 1;
    return &file;
}}
''')

    def filter(self, pdef):
        '''keep only the documentation of parameters the probe link has'''
        sys.path.insert(0, self.generator.bld.srcnode.find_node('Tools/scripts').abspath())
        import param_names_from_elf
        probe = self.inputs[-1]
        with open(probe.abspath(), 'rb') as f:
            elf = param_names_from_elf.ELFFile(f)
            cls, addr, size = param_names_from_elf.find_top_level(elf, None)
            walker = param_names_from_elf.VarInfoWalker(elf)
            walker.walk(addr, size // walker.info_size)
        # parameters scripts add at run time are not in the ELF
        keep = Utils.to_list(self.env.PARAM_METADATA_KEEP)
        filtered = param_names_from_elf.filter_pdef(pdef, walker.names, walker.dynamic + keep)
        Logs.info("%s: parameter metadata for %u of %u documented parameters" % (
            self.generator.program_name,
            sum(len(v) for k, v in filtered.items() if k != 'json'),
            sum(len(v) for k, v in pdef.items() if k != 'json')))
        return filtered

@feature('ap_param_metadata')
@before_method('process_source')
def ap_param_metadata(self):
    '''link the vehicle's parameter metadata into its ROMFS as @ROMFS/param/apm.pdef.json.xz (or .gz)'''
    outdir = self.bld.bldnode.make_node('param_metadata/' + self.program_name)
    outdir.mkdir()
    cpp = outdir.make_node('param_metadata.cpp')
    # everything param_parse.py reads the documentation from
    docs = self.bld.srcnode.ant_glob('Tools/autotest/param_metadata/*.py libraries/**/*.cpp libraries/**/*.h '
                                     'libraries/AP_Scripting/**/*.lua')
    docs += self.path.ant_glob('*.cpp *.h')
    compressed = outdir.make_node('apm.pdef.json.' + self.env.PARAM_METADATA)
    self.param_metadata_task = self.create_task('param_metadata', src=docs, tgt=[cpp, compressed])
    self.param_metadata_cpp = cpp
    self.source = self.to_nodes(self.source) + [cpp]

@feature('ap_param_metadata')
@after_method('process_use', 'post_link')
def ap_param_metadata_probe(self):
    '''
    with PARAM_METADATA_FILTER, link the program once without its metadata
    and walk that ELF's var_info tables, so only the parameters the build
    has are documented.  Its tables are the same as the final link's
    '''
    if not self.env.PARAM_METADATA_FILTER or not getattr(self, 'link_task', None):
        return
    objs = [t.outputs[0] for t in self.compiled_tasks if self.param_metadata_cpp not in t.inputs]
    probe_elf = self.param_metadata_cpp.parent.make_node(self.program_name + '.probe.elf')
    probe = self.create_task(self.link_task.__class__.__name__, src=objs, tgt=probe_elf)
    probe.env = self.link_task.env.derive()
    # its own map file, so the final link's is left alone
    probe.env.LINKFLAGS = [re.sub(r'-Wl,-Map,[^,]*,', '-Wl,-Map,%s,' % (probe_elf.abspath() + '.map'), flag)
                           for flag in self.link_task.env.LINKFLAGS]
    probe.dep_nodes = list(getattr(self.link_task, 'dep_nodes', []))
    for t in self.link_task.run_after:
        probe.set_run_after(t)
    self.param_metadata_task.inputs.append(probe_elf)
    self.param_metadata_task.set_run_after(probe)

@conf
def ap_program(bld,
               program_groups='bin',
               program_dir=None,
               use_legacy_defines=True,
               program_name=None,
               vehicle_binary=True,
               ap_build_type=None,
               allow_nonflight_symbols=False,
               **kw):
    if 'target' in kw:
        bld.fatal('Do not pass target for program')
    if 'defines' not in kw:
        kw['defines'] = []
    if 'source' not in kw:
        kw['source'] = bld.path.ant_glob(SOURCE_EXTS)

    if not program_name:
        program_name = bld.path.name

    if use_legacy_defines:
        kw['defines'].extend(get_legacy_defines(bld.path.name, ap_build_type))

    kw['features'] = kw.get('features', []) + bld.env.AP_PROGRAM_FEATURES + ['post_link']

    if bld.env.PARAM_METADATA and vehicle_binary and bld.path.find_node('Parameters.cpp'):
        kw['features'] += ['ap_param_metadata']

    program_groups = Utils.to_list(program_groups)

    if not program_dir:
        program_dir = program_groups[0]

    name = os.path.join(program_dir, program_name)

    tg_constructor = bld.program
    if bld.env.AP_PROGRAM_AS_STLIB:
        tg_constructor = bld.stlib
    else:
        if bld.env.STATIC_LINKING:
            kw['features'].append('static_linking')


    tg = tg_constructor(
        target='#%s' % name,
        name=name,
        program_name=program_name,
        program_dir=program_dir,
        **kw
    )

    tg.env.vehicle_binary = vehicle_binary
    tg.env.ALLOW_NONFLIGHT_SYMBOLS = allow_nonflight_symbols

    if 'use' in kw and bld.env.STATIC_LINKING:
        # ensure we link against vehicle library
        tg.env.append_value('STLIB', [kw['use']])

    for group in program_groups:
        _grouped_programs.setdefault(group, {}).update({tg.name : tg})

    return tg


@conf
def ap_example(bld, **kw):
    kw['program_groups'] = 'examples'
    ap_program(bld, use_legacy_defines=False, vehicle_binary=False, **kw)

def unique_list(items):
    '''remove duplicate elements from a list while maintaining ordering'''
    return list(OrderedDict.fromkeys(items))

@conf
def ap_stlib(bld, **kw):
    if 'name' not in kw:
        bld.fatal('Missing name for ap_stlib')
    if 'ap_vehicle' not in kw:
        bld.fatal('Missing ap_vehicle for ap_stlib')
    if 'ap_libraries' not in kw:
        bld.fatal('Missing ap_libraries for ap_stlib')

    kw['ap_libraries'] = unique_list(kw['ap_libraries'] + bld.env.AP_LIBRARIES)
    for l in kw['ap_libraries']:
        bld.ap_library(l, kw['ap_vehicle'], kw.get('ap_build_type'))

    # Pull the shared 'dronecan_libs' objects target (see
    # _build_common_taskgens()) in via 'use'
    if 'dynamic_source' not in kw and \
            (bld.get_board().with_can or bld.env.HAL_NUM_CAN_IFACES) and \
            not bld.env.AP_PERIPH:
        kw['use'] = unique_list(Utils.to_list(kw.get('use', [])) + ['dronecan_libs'])

    kw['features'] = kw.get('features', []) + ['cxx', 'cxxstlib']
    kw['target'] = kw['name']
    kw['source'] = []

    bld.stlib(**kw)

_created_program_dirs = set()
@feature('cxxstlib', 'cxxprogram')
@before_method('process_rule')
def ap_create_program_dir(self):
    if not hasattr(self, 'program_dir'):
        return
    if self.program_dir in _created_program_dirs:
        return
    self.bld.bldnode.make_node(self.program_dir).mkdir()
    _created_program_dirs.add(self.program_dir)

@feature('cxxstlib')
@before_method('process_rule')
def ap_stlib_target(self):
    if self.target.startswith('#'):
        self.target = self.target[1:]
    self.target = '#%s' % os.path.join('lib', self.target)

@conf
def ap_find_tests(bld, use=[], DOUBLE_PRECISION_SOURCES=[]):
    if not bld.env.HAS_GTEST:
        return

    features = []
    if bld.cmd == 'check':
        features.append('test')

    tests_use = list(Utils.to_list(use))  # copy: don't modify the caller's list
    tests_use.append('GTEST')

    includes = [bld.srcnode.abspath() + '/tests/']

    for f in bld.path.ant_glob(incl='*.cpp'):
        t = ap_program(
            bld,
            features=features,
            includes=includes,
            source=[f],
            use=tests_use,
            program_name=f.change_ext('').name,
            program_groups='tests',
            use_legacy_defines=False,
            vehicle_binary=False,
            cxxflags=['-Wno-undef'],
        )
        filename = os.path.basename(f.abspath())
        if filename in DOUBLE_PRECISION_SOURCES:
            t.env.CXXFLAGS = set_double_precision_flags(t.env.CXXFLAGS)

_versions = []

@conf
def ap_version_append_str(ctx, k, v, consistent_v=None):
    if ctx.env.CONSISTENT_BUILDS and consistent_v is not None:
        v = consistent_v # override with consistent value
    else:
        v = os.environ.get(k, v) # use v unless defined in environment

    ctx.env['AP_VERSION_ITEMS'] += [(k, f'"{v}"')]

@conf
def ap_version_append_int(ctx, k, v, consistent_v=None):
    if ctx.env.CONSISTENT_BUILDS and consistent_v is not None:
        v = consistent_v # override with consistent value
    else:
        v = os.environ.get(k, v) # use v unless defined in environment

    ctx.env['AP_VERSION_ITEMS'] += [(k, f'{v}')]

@conf
def write_version_header(ctx, tgt):
    with open(tgt, 'w') as f:
        print(
'''// auto-generated header, do not edit

#pragma once

#ifndef FORCE_VERSION_H_INCLUDE
#error ap_version.h should never be included directly. You probably want to include AP_Common/AP_FWVersion.h
#endif
''', file=f)

        for k, v in ctx.env['AP_VERSION_ITEMS']:
            print('#define {} {}'.format(k, v), file=f)

@conf
def ap_find_benchmarks(bld, use=[]):
    if not bld.env.HAS_GBENCHMARK:
        return

    includes = [bld.srcnode.abspath() + '/benchmarks/']
    to_remove = '-Werror=suggest-override'

    for f in bld.path.ant_glob(incl='*.cpp'):
        t = ap_program(
            bld,
            features=['gbenchmark'],
            includes=includes,
            source=[f],
            use=use,
            vehicle_binary=False,
            program_name=f.change_ext('').name,
            program_groups='benchmarks',
            use_legacy_defines=False,
        )
        # only the benchmark sources include the gbenchmark header
        t.env.CXXFLAGS = [x for x in t.env.CXXFLAGS if x != to_remove]

def test_summary(bld):
    from io import BytesIO
    import sys

    if not hasattr(bld, 'utest_results'):
        Logs.info('check: no test run')
        return

    fails = []

    for filename, exit_code, out, err in bld.utest_results:
        Logs.pprint('GREEN' if exit_code == 0 else 'YELLOW',
                    '    %s' % filename,
                    'returned %d' % exit_code)

        if exit_code != 0:
            fails.append(filename)
        elif not bld.options.check_verbose:
            continue

        if len(out):
            buf = BytesIO(out)
            for line in buf:
                print("    OUT: %s" % line.decode(), end='', file=sys.stderr)
            print()

        if len(err):
            buf = BytesIO(err)
            for line in buf:
                print("    ERR: %s" % line.decode(), end='', file=sys.stderr)
            print()

    if not fails:
        Logs.info('check: All %u tests passed!' % len(bld.utest_results))
        return

    Logs.error('check: %u of %u tests failed' %
               (len(fails), len(bld.utest_results)))

    for filename in fails:
        Logs.error('    %s' % filename)

    bld.fatal('check: some tests failed')

_build_commands = {}

def _process_build_command(bld):
    # bld.options is shared by every command in this invocation, so
    # take a copy rather than extending its list; otherwise `waf copter
    # plane` would also build copter's programs during the plane command
    bld.program_groups = list(bld.options.program_group)

    if bld.cmd not in _build_commands:
        return

    params = _build_commands[bld.cmd]

    targets = params['targets']
    if targets:
        if bld.targets:
            bld.targets += ',' + targets
        else:
            bld.targets = targets

    program_group_list = Utils.to_list(params['program_group_list'])
    bld.program_groups.extend(program_group_list)

def build_command(name,
                   targets=None,
                   program_group_list=[],
                   doc='build shortcut'):
    _build_commands[name] = dict(
        targets=targets,
        program_group_list=program_group_list,
    )

    class context_class(Build.BuildContext):
        cmd = name
    context_class.__doc__ = doc

def _select_programs_from_group(bld):
    groups = bld.program_groups
    if not groups:
        if bld.targets:
            groups = []
        else:
            groups = ['bin']

    possible_groups = list(_grouped_programs.keys())
    possible_groups.remove('bin')       # Remove `bin` so as not to duplicate all items in bin
    if 'all' in groups:
        groups = possible_groups

    for group in groups:
        if group not in _grouped_programs:
            bld.fatal(f'Group {group} not found, possible groups: {possible_groups}')

        target_names = _grouped_programs[group].keys()

        for name in target_names:
            if bld.targets:
                bld.targets += ',' + name
            else:
                bld.targets = name

def options(opt):
    opt.ap_groups = {
        'configure': opt.add_option_group('Ardupilot configure options'),
        'linux': opt.add_option_group('Linux boards configure options'),
        'build': opt.add_option_group('Ardupilot build options'),
        'check': opt.add_option_group('Ardupilot check options'),
        'clean': opt.add_option_group('Ardupilot clean options'),
    }

    g = opt.ap_groups['build']

    g.add_option('--program-group',
        action='append',
        default=[],
        help='''Select all programs that go in <PROGRAM_GROUP>/ for the build.
Example: `waf --program-group examples` builds all examples. The
special group "all" selects all programs.
''')

    g.add_option('--upload',
        action='store_true',
        help='''Upload applicable targets to a connected device. Not all
platforms may support this. Example: `waf copter --upload` means "build
arducopter and upload it to my board".
''')

    g.add_option('--upload-port',
        action='store',
        dest='upload_port',
        default=None,
        help='''Specify the port to be used with the --upload option. For example a port of /dev/ttyS10 indicates that serial port 10 should be used.
''')

    g.add_option('--upload-blueos',
        action='store',
        dest='upload_blueos',
        default=None,
        help='''Automatically upload to a BlueOS device. The argument is the url for the device. http://blueos.local for example.
''')

    g.add_option('--upload-force',
        action='store_true',
        help='''Override board type check and continue loading. Same as using uploader.py --force.
''')

    g.add_option('--define',
        action='append',
        help='Add C++ define to build.')

    g = opt.ap_groups['check']

    g.add_option('--check-verbose',
        action='store_true',
        help='Output all test programs.')

    g = opt.ap_groups['clean']

    g.add_option('--asan',
        action='store_true',
        help='''Build using the Address Sanitizer (Linux and macOS).  Works with
either gcc or clang; select one with the CXX/CC environment variables if
you do not want the default, e.g.:
  CXX=clang++-19 CC=clang-19 ./waf configure --board sitl --asan
llvm-symbolizer must be on the PATH for symbolised reports.
''')

    g.add_option('--ubsan',
        action='store_true',
        help='''Build using the gcc undefined behaviour sanitizer''')

    g.add_option('--ubsan-abort',
        action='store_true',
        help='''Build using the gcc undefined behaviour sanitizer and abort on error''')
    
def build(bld):
    bld.add_pre_fun(_process_build_command)
    bld.add_pre_fun(_select_programs_from_group)
