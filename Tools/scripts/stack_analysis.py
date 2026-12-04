#!/usr/bin/env python3
'''
Static stack usage analysis for ArduPilot ChibiOS firmware

Combines:
 - the call graph and frame sizes from GCC's -fcallgraph-info=su (.ci files)
 - GCC's IPA call graph dumps (-fdump-ipa-cgraph), which give the static
   type and vtable slot of each virtual call
 - DWARF debug info, which gives the class hierarchy and the method in each
   vtable slot, so virtual calls resolve to the possible overrides; for LTO
   builds its inline call chains restore the source caller of final ELF calls
 - disassembly of the ELF, for functions with no call graph info (ChibiOS
   kernel, newlib, assembly) and to find Functor callbacks given to the
   scheduler and device buses

Build with:

  ./waf configure --board X --stack-analysis
  ./waf plane

Build only one vehicle in the board directory. If several vehicles have
been built there, run ./waf clean and rebuild the selected firmware first.

then:

  Tools/scripts/stack_analysis.py build/X --elf build/X/bin/arduplane [--threads threads.txt]

The worst case for each thread is the deepest path through the call
graph from its entry point. Recursive functions can declare a bound in a
comment immediately above their definition:

  // @StackCallLimit: 3
  // Reason for the bound, based on a runtime invariant.

The value is the maximum number of simultaneous calls to that source function,
including the initial call. One means the function cannot re-enter. For mutual
recursion, the
annotated functions must intersect every cycle. The bound is an assertion
by the author, not a runtime check or an automatically verified invariant.
With --check, every reachable recursive cycle must have such bounds.
For ELF-only functions, stack_analysis_suppressions.txt can contain
"# @StackCallLimit: N function-regex" with the justification nearby.
A function with a variable-length stack array or alloca() declares its
largest dynamic allocation in bytes the same way:

  // @StackDynamicMax: 64
  // Reason for the bound.

The value is added to the function's fixed frame. With --check, every
reachable dynamic frame must have such a bound.
Unbounded cycles count each function once for the diagnostic estimate;
they cannot pass --check. Calls that cannot be resolved are counted and
can be listed with --unresolved.
Shared telemetry methods retain the receiver type for calls on this.
Suppression rules can depend on an ancestor and a chain of intermediate
methods, so unrelated callers keep their ordinary call graph. Contexts
are shown on paths; separate contexts can count a function more than once.

The result is an estimate. It can be too high, as the call graph includes
paths that can't happen at runtime (see stack_analysis_suppressions.txt),
and too low because of these known gaps:
 - unresolved indirect calls, mostly C function pointers and calls hidden
   in macros
 - virtual calls through a secondary base class can miss the override
 - Functor callbacks registered with the scheduler and device buses are
   mostly not found yet, so timer, io and bus thread callbacks are missing
 - most runtime thread stack sizes are inferred from creation sites.
   If the entry point, name or stack size cannot be determined, --check
   reports the analysis as incomplete
 - interrupt and exception frames pushed onto a thread's stack are not
   included
 - only the vehicle setup()/loop() and the code of their callers are
   analysed for the main thread, not other code run during startup by
   functions called through pointers

AP_FLAKE8_CLEAN
'''

import argparse
import ast
import bisect
import glob
import json
import os
import re
import subprocess
import sys
import tempfile

INDIRECT = '__indirect_call'

# Shared telemetry methods call virtual methods on their own receiver.
# Keep that receiver's type when a derived handler calls these methods.
RECEIVER_BASES = ('AP_RCTelemetry',)

# thread name -> regex on demangled entry function(s)
THREAD_ENTRIES = [
    ('main', r'^AP_Vehicle::(setup|loop)\(\)$|^(setup|loop)\(\)$'),
    ('timer', r'^ChibiOS::Scheduler::_timer_thread\('),
    ('rcout', r'^ChibiOS::Scheduler::_rcout_thread\('),
    ('rcin', r'^ChibiOS::Scheduler::_rcin_thread\('),
    ('io', r'^ChibiOS::Scheduler::_io_thread\('),
    ('storage', r'^ChibiOS::Scheduler::_storage_thread\('),
    ('monitor', r'^ChibiOS::Scheduler::_monitor_thread\('),
    ('UART', r'^ChibiOS::UARTDriver::uart_thread\('),
    ('UART_RX', r'^ChibiOS::UARTDriver::uart_rx_thread\('),
    ('bus', r'^ChibiOS::DeviceBus::bus_thread\('),
    ('IOMCU', r'^void Functor<void>::method_wrapper<AP_IOMCU, &AP_IOMCU::thread_main>'),
    ('log_io', r'^void Functor<void>::method_wrapper<AP_Logger, &AP_Logger::io_thread>'),
    ('FTP', r'^void Functor<void>::method_wrapper<GCS_FTP, &GCS_FTP::worker>'),
    ('dronecan', r'^void Functor<void>::method_wrapper<AP_DroneCAN, &AP_DroneCAN::loop>'),
    ('CANSensor', r'^void Functor<void>::method_wrapper<CANSensor, &CANSensor::loop>'),
    ('mount_calc_po', r'^void Functor<void>::method_wrapper<AP_Mount_Backend, &AP_Mount_Backend::calculate_poi>'),
    ('idle', r'^__idle_thread$'),
]

# callers of a thread's entry points, outermost first. Their frames stay
# on the stack below the entry points, and their other calls are analysed
THREAD_PREFIX = {
    'main': [r'^main$', r'^HAL_ChibiOS::run\(', r'^main_loop\(\)$'],
    'functor': [r'^ChibiOS::Scheduler::thread_create_trampoline\('],
    'UART': [r'^ChibiOS::UARTDriver::uart_thread_trampoline\('],
}

# map names from @SYS/threads.txt onto the entries above
THREAD_NAME_MAP = [
    (r'^Ardu|^(AP_Periph|main|Rover|Blimp|AntennaTracker)$', 'main'),
    (r'^(OTG\d|UART\d+)$', 'UART'),
    (r'^(I2C|SPI)\d+$', 'bus'),
    (r'^dronecan_\d+$', 'dronecan'),
    # ChibiOS truncates thread names
    (r'^mount_calc_poi?$', 'mount_calc_po'),
]

# Functor calls in these functions call callbacks from these task tables
TASK_TABLES = [
    (r'^AP_Scheduler::run\(', r'scheduler_tasks$'),
]

# Functor calls in these functions call callbacks passed to these functions
REGISTRATIONS = [
    (r'^ChibiOS::Scheduler::_run_timers\(', r'::register_timer_process\('),
    (r'^ChibiOS::Scheduler::_run_io\(', r'::register_io_process\('),
    (r'^ChibiOS::DeviceBus::bus_thread\(', r'::register_periodic_callback\('),
    (r'^ChibiOS::Scheduler::thread_create_trampoline\(', r'::thread_create\('),
]

# macros that hide the called method
MACRO_CALLS = {
    'DEV_PRINTF': 'printf',
    'WITH_SEMAPHORE': 'take_blocking',
    'GCS_SEND_TEXT': 'send_text',
}

# statically allocated thread working areas
THREAD_WORKING_AREAS = {
    'timer': '_timer_thread_wa',
    'rcout': '_rcout_thread_wa',
    'rcin': '_rcin_thread_wa',
    'io': '_io_thread_wa',
    'storage': '_storage_thread_wa',
    'monitor': '_monitor_thread_wa',
    'idle': 'ch_c0_idle_thread_wa',
}

# dynamically allocated HAL threads whose entry points have fixed keys
DIRECT_THREAD_STACKS = {
    'bus': ('HAL_DEVICE_THREAD_STACK', 'libraries/AP_HAL_ChibiOS/Device.cpp'),
    'UART_RX': ('HAL_UART_RX_STACK_SIZE', 'libraries/AP_HAL_ChibiOS/UARTDriver.cpp'),
    'UART': ('HAL_UART_STACK_SIZE', 'libraries/AP_HAL_ChibiOS/UARTDriver.cpp'),
}

# bump when the cached DWARF class model changes
CLASS_CACHE_VERSION = 2

# ChibiOS structures that share a thread's working area with its stack
THREAD_STRUCTS = ('ch_thread', 'port_intctx', 'port_extctx')
THREAD_STACK_ALIGNMENT = 8
THREAD_INTERRUPT_SPARE = 64

# calls into these are not followed
DEFAULT_CUT = [r'^AP_HAL::panic\(', r'^chSysHalt$']

KNOWN_ROOTS = ('libraries/', 'modules/', 'Tools/', 'ArduPlane/', 'ArduCopter/', 'Rover/',
               'ArduSub/', 'AntennaTracker/', 'Blimp/')


def strip_partition(title):
    '''remove the file or ltrans partition prefix GCC adds to local symbols'''
    if ':' in title:
        prefix, sym = title.rsplit(':', 1)
        if '/' in prefix or re.search(r'\.(o|c|cpp|cc)$', prefix):
            return sym
    return title


def base_symbol(title):
    '''symbol without partition prefix or GCC clone suffixes'''
    return re.sub(r'\.(constprop|isra|part|lto_priv|cold)\.\d+', '', strip_partition(title))


def normalise_path(path):
    '''map a path from a .ci label onto the source tree'''
    path = path.replace('\\', '/')
    best = None
    for r in KNOWN_ROOTS:
        idx = path.rfind(r)
        if idx != -1 and (best is None or idx < best):
            best = idx
    return path[best:] if best is not None else path


def tu_of(fname):
    '''translation unit key shared by a .ci file and its cgraph dump'''
    base = os.path.basename(fname)
    if '.ltrans' in base or '.wpa.' in base:
        return 'LTO'
    m = re.match(r'(.*\.(?:cpp|c|cc|cxx|C|S))(?:\.\d+)?\.(?:ci|\d+i\.cgraph)$', fname)
    return normalise_path(m.group(1)) if m else fname


def graph_files_newer_than_elf(files, elf_file):
    '''call graph files rebuilt after this ELF belong to a later build'''
    elf_mtime = os.stat(elf_file).st_mtime_ns
    return [f for f in files if os.stat(f).st_mtime_ns > elf_mtime]


def validate_graph_files(files):
    '''reject multiple vehicle builds of the same translation unit'''
    by_tu = {}
    for fname in files:
        tu = tu_of(fname)
        # Each LTO partition has its own graph even though they share the
        # LTO translation-unit key used for virtual-call resolution.
        if tu == 'LTO':
            continue
        if tu in by_tu:
            raise ValueError('multiple call graphs for %s: %s and %s; clean the board build directory '
                             'and rebuild only the selected firmware' % (tu, by_tu[tu], fname))
        by_tu[tu] = fname


def source_tu(loc):
    '''translation unit containing a source call site'''
    m = re.match(r'(.*\.(?:cpp|c|cc|cxx|C|S)):\d+:\d+$', loc)
    return normalise_path(m.group(1)) if m else None


def demangle_list(cxxfilt, names):
    try:
        out = subprocess.run([cxxfilt], input='\n'.join(names), capture_output=True,
                             text=True, check=True).stdout.splitlines()
        if len(out) == len(names):
            return dict(zip(names, out))
    except (OSError, subprocess.CalledProcessError):
        pass
    return {n: n for n in names}


def short_name(demangled):
    '''unqualified name of a demangled function'''
    depth = 0
    for i, c in enumerate(demangled):
        if c == '<':
            depth += 1
        elif c == '>':
            depth -= 1
        elif c == '(' and depth == 0:
            demangled = demangled[:i]
            break
    m = re.search(r'([~\w]+|operator\S+)\s*$', demangled)
    return m.group(1) if m else demangled


def type_name(t):
    '''unqualified class name from a GCC dump type string'''
    t = re.sub(r'\b(const|volatile|struct|class|union)\s+', '', t).strip()
    depth = 0
    last = 0
    for i, c in enumerate(t):
        if c == '<':
            depth += 1
        elif c == '>':
            depth -= 1
        elif c == ':' and depth == 0 and t[i:i+2] == '::':
            last = i + 2
    return t[last:]


class Func:
    __slots__ = ('title', 'name', 'names', 'loc', 'size', 'dynamic', 'edges', 'tu', 'origin', 'context')

    def __init__(self, title, name, loc, size, dynamic, tu, origin):
        self.title = title
        self.name = name
        self.names = set()
        self.loc = loc
        self.size = size
        self.dynamic = dynamic
        self.edges = []
        self.tu = tu
        self.origin = origin
        self.context = ''


class Program:
    '''everything known about the firmware'''

    def __init__(self, cxxfilt):
        self.cxxfilt = cxxfilt
        self.funcs = {}
        self.by_symbol = {}
        self.by_exact_symbol = {}
        self.demangled = {}
        self.poly_by_func = {}
        self.poly_by_symbol = {}
        self.poly_by_tu = {}
        self.elf_addr = {}
        self.elf_names_at = {}
        self.elf_func_addr = {}
        self.elf_frames = {}
        self.elf_dynamic = set()
        self.elf_indirect = {}
        self.elf_calls = {}
        self.elf_returns = {}
        self.consts = {}
        self.data_syms = []
        self.sections = []
        self.sym_values = {}
        self.lto = False
        self.elf_call_sites = []
        self.inline_sites = {}

    def load_ci(self, files):
        '''call graph and frame sizes from -fcallgraph-info=su'''
        validate_graph_files(files)
        node_re = re.compile(r'^node: \{ title: "([^"]*)" label: "([^"]*)"')
        edge_re = re.compile(r'^edge: \{ sourcename: "([^"]*)" targetname: "([^"]*)"'
                             r'(?: label: "([^"]*)")?')
        for fname in files:
            tu = tu_of(fname)
            edges = []
            local = {}
            with open(fname) as f:
                for line in f:
                    m = node_re.match(line)
                    if m:
                        fn = self.add_ci_node(m.group(1), m.group(2), tu)
                        if fn is not None:
                            local[fn.title] = fn
                        continue
                    m = edge_re.match(line)
                    if m:
                        edges.append(m.groups())
            for src, dst, loc in edges:
                fn = local.get(src)
                if fn is not None:
                    fn.edges.append((dst, normalise_path(loc) if loc is not None else 'ci'))

    def add_ci_node(self, title, label, tu):
        parts = label.split('\\n')
        if len(parts) < 3:
            return None
        m = re.match(r'(\d+) bytes \(([a-z,]+)\)', parts[2])
        if not m or title in self.funcs:
            return None
        dynamic = 'dynamic' in m.group(2) and 'bounded' not in m.group(2)
        f = Func(title, parts[0], parts[1], int(m.group(1)), dynamic, tu, 'ci')
        self.funcs[title] = f
        self.by_symbol.setdefault(base_symbol(title), []).append(f)
        self.by_exact_symbol.setdefault(strip_partition(title), []).append(f)
        return f

    def exact_symbol_funcs(self, title):
        '''functions for this exact symbol, ignoring a local partition prefix'''
        return self.by_exact_symbol.get(strip_partition(title), [])

    def load_cgraph_dumps(self, files):
        '''static type and vtable slot of virtual calls from -fdump-ipa-cgraph'''
        validate_graph_files(files)
        node_re = re.compile(r'^(\S+)/\d+ \(')
        poly_re = re.compile(r'^\s+Polymorphic indirect call of type (.*?) token:(\d+)')
        for fname in files:
            tu = tu_of(fname)
            cur = None
            with open(fname, errors='replace') as f:
                for line in f:
                    m = node_re.match(line)
                    if m:
                        cur = base_symbol(m.group(1))
                        continue
                    m = poly_re.match(line)
                    if m and cur is not None:
                        key = (type_name(m.group(1)), int(m.group(2)))
                        self.poly_by_func.setdefault((tu, cur), set()).add(key)
                        self.poly_by_symbol.setdefault(cur, set()).add(key)
                        self.poly_by_tu.setdefault(tu, set()).add(key)

    def load_elf(self, elf_file):
        '''symbols, initialised data and disassembly of the firmware'''
        from elftools.elf.elffile import ELFFile
        with open(elf_file, 'rb') as f:
            elf = ELFFile(f)
            for s in elf.get_section_by_name('.symtab').iter_symbols():
                self.sym_values.setdefault(s.name, (s['st_value'], s['st_size']))
                if s['st_info']['type'] == 'STT_FUNC' and s['st_value'] != 0:
                    self.elf_addr.setdefault(s['st_value'] & ~1, s.name)
                    self.elf_names_at.setdefault(s['st_value'] & ~1, []).append(s.name)
                elif s['st_info']['type'] == 'STT_OBJECT' and s['st_size'] > 0:
                    self.data_syms.append((s.name, s['st_value'], s['st_size']))
            for sec in elf.iter_sections():
                if sec['sh_addr'] and sec['sh_type'] == 'SHT_PROGBITS':
                    self.sections.append((sec['sh_addr'], sec.data()))
        self.disassemble(elf_file)
        if self.lto:
            self.load_inline_sites(elf_file)

    def read_data(self, addr, size):
        for base, data in self.sections:
            if base <= addr and addr + size <= base + len(data):
                return data[addr-base:addr-base+size]
        return None

    def disassemble(self, elf_file):
        '''frame sizes, direct calls and constants for every function in the ELF'''
        objdump = re.sub(r'c\+\+filt$', 'objdump', self.cxxfilt)
        res = subprocess.run([objdump, '-d', '--no-show-raw-insn', elf_file],
                             capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError('%s failed: %s' % (objdump, res.stderr.strip()))
        out = res.stdout
        func = None
        func_addr = None
        regs = {}
        insns = []
        # local symbols can name several bodies; merge them conservatively
        dup_names = set()
        dup_prev = None

        def finish_body():
            if dup_prev is not None:
                self.elf_frames[func] = max(self.elf_frames[func], dup_prev[0])
                self.elf_indirect[func] = max(self.elf_indirect[func], dup_prev[1])

        def constant_return():
            # Only accept an unconditional, two-instruction constant return.
            if func is not None and func not in dup_names and len(insns) == 2 and re.fullmatch(r'bx\s+lr', insns[1]):
                m = re.fullmatch(r'movs?(?:\.w)?\s+r0,\s*#(\d+)', insns[0])
                if m:
                    for name in self.elf_names_at.get(func_addr, (func,)):
                        self.elf_returns[name] = int(m.group(1))

        for line in out.splitlines():
            m = re.match(r'^([0-9a-f]+) <(.+)>:$', line)
            if m:
                constant_return()
                finish_body()
                func = m.group(2)
                func_addr = int(m.group(1), 16)
                insns = []
                if func in self.elf_frames:
                    dup_names.add(func)
                    dup_prev = (self.elf_frames[func], self.elf_indirect[func])
                else:
                    dup_prev = None
                    self.elf_func_addr[func] = func_addr
                    self.elf_calls[func] = set()
                    self.consts[func] = set()
                self.elf_frames[func] = 0
                self.elf_indirect[func] = 0
                regs = {}
                continue
            if func is None:
                continue
            am = re.match(r'^\s*([0-9a-f]+):\s*\t(.*)$', line)
            if am is None:
                continue
            addr = int(am.group(1), 16)
            insn = am.group(2)
            if len(insns) < 3:
                insns.append(insn.split(';', 1)[0].strip())
            m = re.match(r'(push|stmdb)(?:\.w)?\s+(?:sp!,\s*)?\{([^}]*)\}', insn)
            if m:
                self.elf_frames[func] += 4 * len(m.group(2).split(','))
                continue
            m = re.match(r'vpush\s+\{([^}]*)\}', insn)
            if m:
                n = 0
                rlist = [r.strip() for r in m.group(1).split(',')]
                for r in rlist:
                    if '-' in r:
                        a, b = r.split('-')
                        n += int(b[1:]) - int(a[1:]) + 1
                    else:
                        n += 1
                self.elf_frames[func] += 4 * n * (2 if rlist[0].startswith('d') else 1)
                continue
            m = re.match(r'sub(?:w|\.w)?\s+sp,\s*(?:sp,\s*)?#(\d+)', insn)
            if m:
                self.elf_frames[func] += int(m.group(1))
                continue
            # pre-indexed stores that move sp, e.g. strd ip, lr, [sp, #-16]!
            m = re.match(r'(?:str|strd|vstr)\S*\s+.*\[sp,\s*#-(\d+)\]!', insn)
            if m:
                self.elf_frames[func] += int(m.group(1))
                continue
            if re.match(r'sub(?:w|\.w|s)?\s+sp,\s*(?:sp,\s*)?(?:r\d+|ip|lr)\b', insn):
                # variable sized frame
                self.elf_dynamic.add(func)
                continue
            if re.match(r'ldr(?:\.w)?\s+pc,\s*\[sp\],\s*#4\b', insn):
                # Thumb-2 single-register pop returning to the saved PC.
                continue
            vm = re.fullmatch(r'__(.+)_veneer', func)
            if vm and (re.match(r'ldr\S*\s+pc,', insn) or re.match(r'bx\s+(?:r\d+|ip)\b', insn)):
                # Linker long-branch veneers tail-call the function named by
                # the stub rather than making an unresolved indirect call.
                target = vm.group(1)
                if target in self.sym_values:
                    self.elf_calls[func].add(target)
                    self.elf_call_sites.append((addr, func, target))
                else:
                    self.elf_indirect[func] += 1
                    self.elf_call_sites.append((addr, func, INDIRECT))
                continue
            if re.match(r'(?:blx|bx)\s+(?:r\d+|ip)\b', insn) or re.match(r'(?:ldr|mov)\S*\s+pc,', insn):
                # call or tail call through a register
                self.elf_indirect[func] += 1
                self.elf_call_sites.append((addr, func, INDIRECT))
                continue
            m = re.match(r'(bl|blx|b(?:eq|ne|cs|hs|cc|lo|mi|pl|vs|vc|hi|ls|ge|lt|gt|le|al)?(?:\.w|\.n)?'
                         r'|cbn?z\s+\S+,)\s+[0-9a-f]+ <([^>+]+)(?:\+0x[0-9a-f]+)?>', insn)
            if m:
                if m.group(1) in ('bl', 'blx') or m.group(2) != func:
                    # calls, and branches into other functions
                    self.elf_calls[func].add(m.group(2))
                    self.elf_call_sites.append((addr, func, m.group(2)))
                continue
            m = re.match(r'\.word\s+0x([0-9a-f]+)', insn)
            if m:
                self.consts[func].add(int(m.group(1), 16))
                continue
            m = re.match(r'movw\s+(r\d+|ip|lr),\s*#(\d+)', insn)
            if m:
                regs[m.group(1)] = int(m.group(2))
                continue
            m = re.match(r'movt\s+(r\d+|ip|lr),\s*#(\d+)', insn)
            if m and m.group(1) in regs:
                self.consts[func].add(regs.pop(m.group(1)) | (int(m.group(2)) << 16))
        constant_return()
        finish_body()
        for name in dup_names:
            self.elf_returns.pop(name, None)

    def load_inline_sites(self, elf_file):
        '''DWARF inline call chains for final LTO call instructions'''
        from elftools.elf.elffile import ELFFile

        addrs = sorted({addr for addr, _, _ in self.elf_call_sites})
        locations = {}
        with open(elf_file, 'rb') as f:
            dwarf = ELFFile(f).get_dwarf_info()
            for cu in dwarf.iter_CUs():
                lines = dwarf.line_program_for_CU(cu)
                if lines is None:
                    continue
                previous = None
                for entry in lines.get_entries():
                    state = entry.state
                    if state is None:
                        continue
                    if previous is not None and not previous.end_sequence and state.address > previous.address:
                        first = bisect.bisect_left(addrs, previous.address)
                        last = bisect.bisect_left(addrs, state.address)
                        if first != last:
                            # DWARF 5 indices are zero based, with entry 0 for the CU
                            v5 = lines.header.version >= 5
                            file_entry = lines['file_entry'][previous.file - (0 if v5 else 1)]
                            dirname = ''
                            if v5:
                                dirname = lines['include_directory'][file_entry.dir_index].decode(errors='replace')
                            elif file_entry.dir_index:
                                dirname = lines['include_directory'][file_entry.dir_index - 1].decode(errors='replace')
                            path = normalise_path(os.path.join(dirname,
                                                               file_entry.name.decode(errors='replace')))
                            loc = '%s:%u:%u' % (path, previous.line, previous.column)
                            for addr in addrs[first:last]:
                                locations.setdefault(addr, loc)
                    previous = state

        addr2line = re.sub(r'c\+\+filt$', 'addr2line', self.cxxfilt)
        chains = self.addr2line_chains(addr2line, elf_file, addrs)

        for addr, outer, _ in self.elf_call_sites:
            loc = locations.get(addr)
            chain = tuple(chains.get(addr, ()))
            if loc is not None and chain:
                key = (base_symbol(outer), loc)
                self.inline_sites.setdefault(key, set()).add(chain)

    @staticmethod
    def addr2line_chains(addr2line, elf_file, addrs):
        '''parse the inline function chains reported for final call sites'''
        output = subprocess.run([addr2line, '-a', '-f', '-i', '-e', elf_file],
                                input=''.join('0x%x\n' % addr for addr in addrs),
                                capture_output=True, text=True, check=True).stdout
        chains = {}
        addr = None
        function = True
        for line in output.splitlines():
            if re.fullmatch(r'0x[0-9a-fA-F]+', line):
                addr = int(line, 16)
                chains[addr] = []
                function = True
            elif addr is not None:
                if function and line != '??':
                    chains[addr].append(line)
                function = not function
        return chains

    def inline_contexts(self, f, loc):
        return self.inline_sites.get((base_symbol(f.title), loc), ())

    def remove_unlinked(self):
        '''drop functions with call graph info that the linker discarded'''
        if not self.sym_values:
            return 0
        removed = 0
        for sym in list(self.by_symbol.keys()):
            fs = self.by_symbol[sym]
            keep = [f for f in fs if f.origin != 'ci' or sym in self.sym_values or
                    strip_partition(f.title) in self.sym_values]
            if len(keep) != len(fs):
                removed += len(fs) - len(keep)
                for f in fs:
                    if f not in keep:
                        self.funcs.pop(f.title, None)
                        exact = strip_partition(f.title)
                        self.by_exact_symbol[exact].remove(f)
                        if not self.by_exact_symbol[exact]:
                            del self.by_exact_symbol[exact]
                if keep:
                    self.by_symbol[sym] = keep
                else:
                    del self.by_symbol[sym]
        return removed

    def add_elf_funcs(self):
        '''add functions that have no call graph info'''
        for name, frame in self.elf_frames.items():
            if self.exact_symbol_funcs(name):
                continue
            # another name for a function that has call graph info,
            # e.g. the C1/C2 constructor aliases
            addr = self.elf_func_addr.get(name)
            alias = None
            for other in self.elf_names_at.get(addr, []):
                if other != name and self.exact_symbol_funcs(other):
                    alias = self.exact_symbol_funcs(other)
                    break
            if alias is not None:
                self.by_exact_symbol[strip_partition(name)] = alias
                bucket = self.by_symbol.setdefault(base_symbol(name), [])
                bucket.extend(f for f in alias if f not in bucket)
                continue
            f = Func(name, name, 'elf', frame, name in self.elf_dynamic, 'ELF', 'elf')
            for c in self.elf_calls.get(name, []):
                f.edges.append((c, 'elf'))
            for i in range(self.elf_indirect.get(name, 0)):
                f.edges.append((INDIRECT, 'elf:%s:%u' % (name, i)))
            self.funcs[name] = f
            self.by_symbol.setdefault(base_symbol(name), []).append(f)
            self.by_exact_symbol.setdefault(strip_partition(name), []).append(f)

    def demangle_all(self):
        names = set(self.by_symbol.keys())
        names.update(self.elf_returns.keys())
        names.update(sym for chains in self.inline_sites.values() for chain in chains for sym in chain)
        self.demangled = demangle_list(self.cxxfilt, sorted(names))
        # unqualified function names, for matching against call sites. A
        # function can have several names when symbols are aliases
        for f in self.all_funcs():
            f.names = set()
        for sym, fs in self.by_symbol.items():
            name = short_name(self.demangled.get(sym, sym))
            for f in fs:
                f.names.add(name)
                if base_symbol(f.title) == sym:
                    f.name = name

    def demangle(self, f):
        return self.demangled.get(f.title, self.demangled.get(base_symbol(f.title), f.title))

    def describe(self, f):
        return self.demangle(f) + (' [%s]' % f.context if f.context else '')

    def all_funcs(self):
        return list(self.funcs.values())


def dwarf_vtable_slot(expression_parser, loc):
    if not isinstance(loc, list):
        return None
    expression = expression_parser.parse_expr(loc)
    if len(expression) == 1 and expression[0].op_name == 'DW_OP_constu':
        return expression[0].args[0]
    return None


class ClassModel:
    '''class hierarchy and vtable slots from DWARF'''

    def __init__(self):
        self.bases = {}
        self.slots = {}
        self.by_unqual = {}
        self.derived = {}
        self.struct_sizes = {}
        self.cu_names = set()

    def load(self, elf_file, cache):
        st = os.stat(elf_file)
        key = '%u:%u:%u' % (CLASS_CACHE_VERSION, st.st_size, st.st_mtime_ns)
        if cache and os.path.exists(cache):
            with open(cache) as f:
                d = json.load(f)
            if d.get('key') == key:
                self.bases = d['bases']
                self.slots = {c: {int(k): v for k, v in s.items()} for c, s in d['slots'].items()}
                self.struct_sizes = d.get('struct_sizes', {})
                self.cu_names = set(d.get('cu_names', []))
                self.index()
                return
        self.parse(elf_file)
        if cache:
            with tempfile.TemporaryDirectory(dir=os.path.dirname(cache)) as tmpdir:
                tmp_cache = os.path.join(tmpdir, 'classes.json')
                with open(tmp_cache, 'w') as f:
                    json.dump({'key': key, 'bases': self.bases, 'slots': self.slots,
                               'struct_sizes': self.struct_sizes, 'cu_names': sorted(self.cu_names)}, f)
                os.replace(tmp_cache, cache)
        self.index()

    def parse(self, elf_file):
        from elftools.dwarf.dwarf_expr import DWARFExprParser
        from elftools.elf.elffile import ELFFile

        def qname(die):
            parts = []
            d = die
            while d is not None and d.tag in ('DW_TAG_class_type', 'DW_TAG_structure_type', 'DW_TAG_namespace'):
                n = d.attributes.get('DW_AT_name')
                parts.append(n.value.decode(errors='replace') if n else '?')
                d = d.get_parent()
            return '::'.join(reversed(parts))

        with open(elf_file, 'rb') as f:
            dw = ELFFile(f).get_dwarf_info()
            expression_parser = DWARFExprParser(dw.structs)
            for cu in dw.iter_CUs():
                n = cu.get_top_DIE().attributes.get('DW_AT_name')
                if n is not None:
                    self.cu_names.add(normalise_path(n.value.decode(errors='replace')))
                for die in cu.iter_DIEs():
                    if die.tag not in ('DW_TAG_class_type', 'DW_TAG_structure_type'):
                        continue
                    if 'DW_AT_declaration' in die.attributes:
                        continue
                    q = qname(die)
                    if q in THREAD_STRUCTS and 'DW_AT_byte_size' in die.attributes:
                        self.struct_sizes[q] = die.attributes['DW_AT_byte_size'].value
                    bases = self.bases.setdefault(q, [])
                    slots = self.slots.setdefault(q, {})
                    for c in die.iter_children():
                        if c.tag == 'DW_TAG_inheritance':
                            b = qname(c.get_DIE_from_attribute('DW_AT_type'))
                            if b not in bases:
                                bases.append(b)
                        elif c.tag == 'DW_TAG_subprogram' and 'DW_AT_vtable_elem_location' in c.attributes:
                            loc = c.attributes['DW_AT_vtable_elem_location'].value
                            ln = c.attributes.get('DW_AT_linkage_name')
                            slot = dwarf_vtable_slot(expression_parser, loc)
                            if slot is not None and ln is not None:
                                slots[slot] = ln.value.decode(errors='replace')

    def index(self):
        for c, bases in self.bases.items():
            self.by_unqual.setdefault(type_name(c), []).append(c)
            for b in bases:
                self.derived.setdefault(b, []).append(c)

    def slot_method(self, cls, slot):
        '''method in a vtable slot, inherited from the primary base if not overridden'''
        seen = set()
        while cls is not None and cls not in seen:
            seen.add(cls)
            s = self.slots.get(cls, {})
            if slot in s:
                return s[slot]
            bases = self.bases.get(cls, [])
            cls = bases[0] if bases else None
        return None

    def targets(self, tname, slot):
        '''linkage names of all methods a call on type tname, slot could reach'''
        result = set()
        todo = list(self.by_unqual.get(tname, []))
        seen = set()
        while todo:
            c = todo.pop()
            if c in seen:
                continue
            seen.add(c)
            m = self.slot_method(c, slot)
            if m:
                result.add(m)
            todo.extend(self.derived.get(c, []))
        return result

    def is_base(self, derived, base):
        '''whether base is derived itself or one of its base classes'''
        todo = [derived]
        seen = set()
        while todo:
            c = todo.pop()
            if c == base:
                return True
            if c not in seen:
                seen.add(c)
                todo.extend(self.bases.get(c, []))
        return False


class Analyser:
    def __init__(self, prog, classes, srcroot, builddir, cut, functors, suppressions=(), call_limits=(),
                 dynamic_limits=()):
        self.p = prog
        self.suppressions = []
        self.via_callees = {}
        for i, (scope, a, b, leaf, via, through) in enumerate(suppressions):
            if via and ' -> ' in via:
                via, callee = via.split(' -> ', 1)
                self.via_callees[i] = re.compile(callee)
            self.suppressions.append((scope, re.compile(a), re.compile(b), leaf,
                                      re.compile(via) if via else None, re.compile(through) if through else None))
        self.suppressed = {}
        self.classes = classes
        self.srcroot = srcroot
        self.builddir = builddir
        self.cut = [re.compile(c) for c in cut]
        self.functors = functors
        self.lines = {}
        self.source_files = {}
        self.call_limit_cache = {}
        self.call_limits = call_limits
        self.dynamic_limits = dynamic_limits
        self.site_info = {}
        self.poly_cache = {}
        self.dispatchers = []
        self.apply_dynamic_limits()
        self.setup_callbacks()
        self.build()

    def source_line(self, path, lineno):
        key = (path, lineno)
        if key not in self.lines:
            if path not in self.source_files:
                self.source_files[path] = None
                for root in (self.srcroot, self.builddir):
                    p = os.path.join(root, path)
                    if os.path.exists(p):
                        with open(p, errors='replace') as f:
                            self.source_files[path] = f.readlines()
                        break
            lines = self.source_files[path]
            self.lines[key] = lines[lineno-1] if lines is not None and 1 <= lineno <= len(lines) else None
        return self.lines[key]

    def site_name(self, loc):
        '''name of the function or method called at loc'''
        m = re.match(r'(.*):(\d+):(\d+)$', loc)
        if not m:
            return None
        line = self.source_line(m.group(1), int(m.group(2)))
        if line is None:
            return None
        col = int(m.group(3)) - 1
        # GCC gives either the end of the called name or the start of the
        # call expression
        m2 = re.search(r'([A-Za-z_~]\w*)\s*$', line[:col])
        if not m2 or not re.match(r'\s*\(', line[col:]):
            m2 = re.match(r'\s*(?:[A-Za-z_]\w*(?:\[[^\]]*\])?\s*(?:->|\.|::)\s*)*([A-Za-z_~]\w*)\s*\(', line[col:])
        if not m2:
            return None
        return MACRO_CALLS.get(m2.group(1), m2.group(1))

    def own_receiver(self, loc, cls):
        '''only bare member calls, this-> calls and qualified base calls
        prove that the caller and callee have the same receiver'''
        m = re.match(r'(.*):(\d+):(\d+)$', loc)
        if not m:
            return False
        line = self.source_line(m.group(1), int(m.group(2)))
        if line is None:
            return False
        col = int(m.group(3)) - 1
        call = re.search(r'([A-Za-z_~]\w*)\s*$', line[:col])
        if not call or not re.match(r'\s*\(', line[col:]):
            call = re.match(r'([A-Za-z_~]\w*)\s*\(', line[col:])
            if not call:
                return False
            before = line[:col].rstrip()
        else:
            before = line[:call.start()].rstrip()
        if before.endswith('->'):
            return re.search(r'\bthis\s*->$', before) is not None
        if before.endswith('.'):
            return False
        if before.endswith('::'):
            qualifier = re.search(r'([\w:]+)::$', before)
            if qualifier is None:
                return False
            receiver = before[:qualifier.start()].rstrip()
            if receiver.endswith('.') or (receiver.endswith('->') and
                                          re.search(r'\bthis\s*->$', receiver) is None):
                return False
            return self.classes.is_base(cls, qualifier.group(1))
        return True

    def owner(self, f):
        return self.owner_name(self.p.demangle(f))

    def owner_name(self, name):
        name = name.split('(', 1)[0]
        cls = name.rsplit('::', 1)[0] if '::' in name else None
        return cls if cls in self.classes.bases else None

    def inline_owners(self, f, loc):
        return {owner for chain in self.p.inline_contexts(f, loc) if chain
                for owner in (self.owner_name(self.p.demangled.get(chain[0], chain[0])),) if owner is not None}

    def contextual(self, f, suffix, context):
        g = Func(f.title + suffix, f.name, f.loc, f.size, f.dynamic, f.tu, f.origin)
        g.names = f.names
        g.context = context
        self.p.demangled[g.title] = self.p.demangle(f)
        self.unresolved[g.title] = set(self.unresolved.get(f.title, ()))
        self.callback_succ[g.title] = set(self.callback_succ.get(f.title, ()))
        return g

    def definition_comments(self, f):
        '''comment lines attached above the source definition of f'''
        m = re.match(r'(.*):(\d+):(\d+)$', f.loc)
        if not m:
            return []
        path, lineno = m.group(1), int(m.group(2))
        comments = []
        in_block = False
        found_comment = False
        for n in range(lineno - 1, max(0, lineno - 100), -1):
            line = self.source_line(path, n)
            if line is None:
                break
            line = line.strip()
            if not line:
                continue
            if in_block or line.endswith('*/'):
                comments.append(line)
                in_block = '/*' not in line
                found_comment = True
            elif line.startswith('//'):
                comments.append(line)
                found_comment = True
            elif found_comment or re.search(r'[;{}]|^#', line):
                break
            # Before the first comment, allow a multiline signature
            # or template declaration, but never cross a function body.
        return comments

    def annotation(self, f, tag, external):
        '''positive integer from "@tag: N" above the definition of f, or from
        a matching external annotation for an ELF-only function'''
        bound = None
        marks = [m.group(1) for line in self.definition_comments(f)
                 for m in re.finditer(r'@%s:[ \t]*([^ \t]*)' % tag, line)]
        if marks:
            if len(marks) != 1 or not re.fullmatch(r'[1-9][0-9]*', marks[0]):
                raise ValueError('%s: @%s must occur once and contain a positive integer' % (f.loc, tag))
            bound = int(marks[0])
        if f.origin == 'elf':
            matches = [limit for pattern, limit in external if pattern.search(self.p.demangle(f))]
            if len(matches) > 1:
                raise ValueError('%s: multiple external @%s annotations match' % (self.p.demangle(f), tag))
            if matches:
                bound = matches[0]
        return bound

    def call_limit(self, f):
        '''read a bound from the comment attached to the source definition'''
        symbol = strip_partition(f.title.split('#', 1)[0])
        key = (f.loc, symbol)
        if key not in self.call_limit_cache:
            # An outlined .part body is within its parent's invocation.  It can
            # share the definition's source location, but must not consume a
            # second unit from the parent's recursion bound.
            if re.search(r'\.part\.\d+$', symbol) and f.origin != 'elf':
                self.call_limit_cache[key] = None
            else:
                self.call_limit_cache[key] = self.annotation(f, 'StackCallLimit', self.call_limits)
        return self.call_limit_cache[key]

    def apply_dynamic_limits(self):
        '''add each @StackDynamicMax to its function's fixed frame'''
        for f in self.p.all_funcs():
            if f.dynamic:
                extra = self.annotation(f, 'StackDynamicMax', self.dynamic_limits)
                if extra is not None:
                    f.size += extra
                    f.dynamic = False

    def add_receiver_contexts(self, cut):
        '''specialise shared methods only across calls on the same object;
        calls through other objects or without source information stay broad'''
        originals = list(self.funcs)
        owners = {f.title: self.owner(f) for f in originals}
        shared = {f.title for f in originals if owners[f.title] in RECEIVER_BASES}
        clones = {}
        todo = []

        def receiver_node(f, cls):
            key = (f.title, cls)
            if key not in clones:
                g = self.contextual(f, '#receiver=' + cls, 'this=' + cls)
                clones[key] = g
                todo.append((f, g, cls))
            return clones[key]

        def successors(f, cls):
            out = {}
            for dst, loc in ([] if f.title in cut else f.edges):
                ts, why = self.targets(f, dst, loc)
                site_owners = self.inline_owners(f, loc) or {owners[f.title]}
                site_owners.discard(None)
                own = bool(site_owners) and all(self.own_receiver(loc, owner) for owner in site_owners)
                shared_caller = bool(site_owners) and all(owner in RECEIVER_BASES for owner in site_owners)
                for t in ts:
                    owner = owners.get(t.title)
                    if own and why == 'virtual' and shared_caller and owner is not None:
                        if not (self.classes.is_base(cls, owner) or self.classes.is_base(owner, cls)):
                            continue
                    if own and t.title in shared and self.classes.is_base(cls, owner):
                        t = receiver_node(t, cls)
                    out[t.title] = t
            return list(out.values())

        for f in originals:
            cls = owners[f.title]
            if cls is not None and any(self.classes.is_base(cls, base) for base in RECEIVER_BASES):
                self.raw_succ[f.title] = successors(f, cls)
        while todo:
            f, g, cls = todo.pop()
            self.raw_succ[g.title] = successors(f, cls)
        self.funcs.extend(clones.values())

    def remove_initialised_statustext(self):
        '''send_textv only services startup text if vehicle_initialised is
        false. Keep the branch unless every linked implementation returns true'''
        predicates = {strip_partition(f.title) for f in self.funcs
                      if f.name == 'vehicle_initialised' or
                      re.search(r'::vehicle_initialised\(', self.p.demangle(f))}
        predicates.update(name for name in self.p.elf_returns
                          if re.search(r'::vehicle_initialised\(', self.p.demangled.get(name, name)))
        if not predicates or not all(self.p.elf_returns.get(name) == 1 for name in predicates):
            return

        def guarded(loc):
            m = re.match(r'(.*):(\d+):(\d+)$', loc)
            if not m:
                return False
            path, lineno = m.group(1), int(m.group(2))
            line = self.source_line(path, lineno)
            previous = self.source_line(path, lineno - 1) if lineno > 1 else None
            return (line is not None and previous is not None and
                    re.fullmatch(r'\s*service_statustext\(\);\s*', line) is not None and
                    re.fullmatch(r'\s*if\s*\(!vehicle_initialised\(\)\)\s*\{\s*', previous) is not None)

        for f in self.funcs:
            if self.p.demangle(f).startswith('GCS::send_textv('):
                calls = [loc for dst, loc in f.edges
                         if any(self.p.demangle(t).startswith('GCS::service_statustext(')
                                for t in self.targets(f, dst, loc)[0])]
                if calls and all(guarded(loc) for loc in calls):
                    self.raw_succ[f.title] = [t for t in self.raw_succ[f.title]
                                              if not self.p.demangle(t).startswith('GCS::service_statustext(')]

    def poly_funcs(self, key):
        if key not in self.poly_cache:
            fs = []
            for ln in self.classes.targets(*key):
                fs.extend(self.p.by_symbol.get(ln, []))
            self.poly_cache[key] = fs
        return self.poly_cache[key]

    def wrappers_in(self, func_names):
        '''Functor method_wrappers whose address is used by these functions'''
        result = set()
        for fn in func_names:
            for c in self.p.consts.get(fn, ()):
                name = self.p.elf_addr.get(c & ~1)
                if name is not None and 'method_wrapper' in name:
                    result.add(name)
        return result

    def setup_callbacks(self):
        '''find the callbacks Functor calls in dispatcher functions can reach'''
        if not self.p.consts:
            return
        callbacks = {}
        data_dem = demangle_list(self.p.cxxfilt, [n for n, _, _ in self.p.data_syms])
        for dispatcher, table in TASK_TABLES:
            r = re.compile(table)
            targets = set()
            for name, addr, size in self.p.data_syms:
                if not r.search(data_dem.get(name, name)):
                    continue
                data = self.p.read_data(addr, size)
                if data is not None:
                    for i in range(0, len(data) - 3, 4):
                        n = self.p.elf_addr.get(int.from_bytes(data[i:i+4], 'little') & ~1)
                        if n is not None and 'method_wrapper' in n:
                            targets.add(n)
                else:
                    # filled in at runtime, look at the code that refers to it
                    users = [fn for fn, cs in self.p.consts.items() if any(addr <= c < addr + size for c in cs)]
                    targets |= self.wrappers_in(users)
            callbacks[dispatcher] = targets
        names = sorted(self.p.elf_frames.keys())
        dem = demangle_list(self.p.cxxfilt, names)
        for dispatcher, registrar in REGISTRATIONS:
            r = re.compile(registrar)
            regs = set(n for n in names if r.search(dem.get(n, n)))
            users = [fn for fn, calls in self.p.elf_calls.items() if calls & regs]
            callbacks.setdefault(dispatcher, set()).update(self.wrappers_in(users))
        self.dispatchers = [(re.compile(d), t) for d, t in callbacks.items()]

    def resolve_indirect(self, f, loc):
        if loc.startswith('elf:'):
            return [], 'elf-indirect'
        name = self.site_name(loc)
        if name is None:
            return [], 'no-name'
        # AP_Vehicle registers this plain function pointer for scheduler
        # delays. It is not a Functor, so the registration scan misses it.
        callers = {self.p.demangle(f)}
        callers.update(self.p.demangled.get(name, name)
                       for chain in self.p.inline_contexts(f, loc) for name in chain)
        if name == '_delay_cb' and any(re.match(r'^AP_HAL::Scheduler::call_delay_cb\(', caller)
                                       for caller in callers):
            targets = [t for t in self.p.all_funcs()
                       if re.match(r'^AP_Vehicle::scheduler_delay_callback\(', self.p.demangle(t))]
            return targets, 'callback' if targets else 'unresolved'
        if name == '_method':
            dem = self.p.demangle(f)
            for r, targets in self.dispatchers:
                if r.search(dem):
                    fs = [x for t in targets for x in self.p.by_symbol.get(base_symbol(t), [])]
                    return fs, 'callback'
            if self.functors == 'all':
                return [x for x in self.p.all_funcs() if 'method_wrapper' in x.title], 'functor-all'
            return [], 'functor'
        if f.tu == 'LTO':
            tu = source_tu(loc)
            keys = set()
            symbol_keys = set()
            for chain in self.p.inline_contexts(f, loc):
                if chain:
                    symbol = base_symbol(chain[0])
                    keys.update(self.p.poly_by_func.get((tu, symbol), ()))
                    symbol_keys.update(self.p.poly_by_symbol.get(symbol, ()))
            scopes = (keys, symbol_keys, self.p.poly_by_tu.get(tu, set()))
        else:
            keys = self.p.poly_by_func.get((f.tu, base_symbol(f.title)), set())
            scopes = (keys, self.p.poly_by_tu.get(f.tu, set()))
        for scope in scopes:
            found = []
            for key in scope:
                found.extend(x for x in self.poly_funcs(key) if name in x.names)
            if found:
                return found, 'virtual'
        return [], 'unresolved'

    def targets(self, f, dst, loc):
        '''functions a call can reach, and a reason when there are none'''
        if dst == INDIRECT:
            fs, how = self.resolve_indirect(f, loc)
            self.site_info[(f.title, loc)] = (how, len(fs))
            return fs, how
        sym = base_symbol(dst)
        if f.origin == 'ci':
            # apply the linker's --wrap renaming to calls from before the
            # link. Calls in the ELF already have their final targets
            if sym.startswith('__real_'):
                sym = sym[len('__real_'):]
            elif '__wrap_' + sym in self.p.by_symbol:
                return self.p.by_symbol['__wrap_' + sym], 'direct'
        g = self.p.funcs.get(dst)
        if g is not None:
            return [g], 'direct'
        exact = self.p.exact_symbol_funcs(dst)
        if exact:
            return exact, 'direct'
        fs = self.p.by_symbol.get(sym, [])
        if not fs:
            # complete and base object constructors and destructors are aliases
            alt = re.sub(r'([CD])([12])E', lambda m: m.group(1) + ('2' if m.group(2) == '1' else '1') + 'E', sym)
            fs = self.p.by_symbol.get(alt, [])
        return fs, 'direct' if fs else 'missing %s' % dst

    def build(self):
        '''resolve every call edge once'''
        funcs = self.p.all_funcs()
        self.funcs = funcs
        cut = set(f.title for f in funcs if any(r.search(self.p.demangle(f)) for r in self.cut))
        self.raw_succ = {}
        self.raw_edge_callers = {}
        self.unresolved = {}
        self.callback_succ = {}
        for f in funcs:
            out = {}
            unres = set()
            callbacks = set()
            # a cut function's own frame counts, but not its calls
            for dst, loc in ([] if f.title in cut else f.edges):
                ts, why = self.targets(f, dst, loc)
                if not ts:
                    unres.add((loc, why))
                if why == 'callback':
                    callbacks.update(t.title for t in ts)
                for t in ts:
                    out[t.title] = t
                    callers = {self.p.demangled.get(chain[0], chain[0])
                               for chain in self.p.inline_contexts(f, loc) if chain}
                    if not callers:
                        callers = {self.p.demangle(f)}
                    self.raw_edge_callers.setdefault((f.title, t.title), []).append(callers)
            self.raw_succ[f.title] = list(out.values())
            self.unresolved[f.title] = unres
            self.callback_succ[f.title] = callbacks
        self.add_receiver_contexts(cut)
        self.remove_initialised_statustext()
        # edges each suppression removes
        self.supp_edges = []
        dem = {f.title: self.p.demangle(f) for f in funcs}
        for scope, a, b, leaf, via, through in self.suppressions:
            edges = set()
            for f in funcs:
                for t in self.raw_succ[f.title]:
                    sites = self.raw_edge_callers.get((f.title, t.title), ({dem[f.title]},))
                    # every possible inline caller at every site must match
                    if b.search(dem[t.title]) and all(all(a.search(name) for name in names) for names in sites):
                        edges.add((f.title, t.title))
            self.supp_edges.append(edges)
        self.variants = {}
        self.leaf_nodes = {}

    def leaf(self, f):
        '''a copy of f that keeps its frame but calls nothing'''
        if f.title not in self.leaf_nodes:
            g = Func(f.title + '#leaf', f.name, f.loc, f.size, f.dynamic, f.tu, f.origin)
            g.names = f.names
            g.context = f.context
            self.p.demangled[g.title] = self.p.demangle(f)
            self.leaf_nodes[f.title] = g
            self.unresolved[g.title] = set()
        return self.leaf_nodes[f.title]

    def applies(self, i, ids):
        '''does suppression i apply to a thread known by these names'''
        scope = self.suppressions[i][0]
        if scope is None:
            return True
        negate, names = scope
        match = bool(ids & names)
        return not match if negate else match

    def variant(self, name, key):
        '''call graph with the suppressions that apply to a thread, matched
        by its name or its category (e.g. UART1 or UART)'''
        ids = {name, key}
        active = frozenset(i for i in range(len(self.suppressions)) if self.applies(i, ids))
        if active not in self.variants:
            self.variants[active] = Variant(self, active)
        return self.variants[active]


class Variant:
    '''worst case depths for one set of active suppressions'''

    def __init__(self, a, active):
        self.a = a
        removed = set()
        leafed = set()
        for i in active:
            if a.suppressions[i][4] is not None:
                continue
            if a.suppressions[i][3]:
                leafed |= a.supp_edges[i]
            else:
                removed |= a.supp_edges[i]
            if a.supp_edges[i]:
                a.suppressed[i] = a.suppressed.get(i, 0) + len(a.supp_edges[i])
        self.succ = {}
        extra = []
        for title, ts in a.raw_succ.items():
            out = []
            for t in ts:
                if (title, t.title) in removed:
                    continue
                if (title, t.title) in leafed:
                    t = a.leaf(t)
                    if t.title not in self.succ:
                        self.succ[t.title] = []
                        extra.append(t)
                out.append(t)
            self.succ[title] = out
        funcs = a.funcs + extra
        funcs = self.contextual_suppressions(funcs, active)
        self.compute(funcs)

    def contextual_suppressions(self, funcs, active):
        '''carry ancestor conditions down calls, optionally only through a
        specified chain. Other callers retain their unsuppressed graph'''
        rules = [i for i in active if self.a.suppressions[i][4] is not None]
        if not rules:
            return funcs
        original = dict(self.succ)
        ancestors = [i for i in rules if i not in self.a.via_callees]
        starts = {f.title: frozenset(i for i in ancestors if self.a.suppressions[i][4].search(self.a.p.demangle(f)))
                  for f in funcs}
        edge_starts = {}
        for f in funcs:
            for t in original[f.title]:
                sites = self.a.raw_edge_callers.get((f.title, t.title), ())
                matched = frozenset(i for i in rules if sites and
                                    (i not in self.a.via_callees or self.a.via_callees[i].search(self.a.p.demangle(t))) and
                                    all(all(self.a.suppressions[i][4].search(name) for name in names)
                                        for names in sites))
                if matched:
                    edge_starts[(f.title, t.title)] = matched
        nodes = {(f.title, frozenset()): f for f in funcs}
        todo = [(f, f, frozenset()) for f in funcs]
        while todo:
            f, g, inherited = todo.pop()
            live = inherited | starts[f.title]
            out = []
            for t in original[f.title]:
                edge_live = live | edge_starts.get((f.title, t.title), frozenset())
                # A via edge must be traversed before it can suppress a call.
                matched = [i for i in edge_live if (f.title, t.title) in self.a.supp_edges[i]
                           and (i in live or i not in self.a.via_callees)]
                for i in matched:
                    self.a.suppressed[i] = self.a.suppressed.get(i, 0) + 1
                if any(not self.a.suppressions[i][3] for i in matched):
                    continue
                if matched:
                    t = self.a.leaf(t)
                    self.succ[t.title] = []
                    nodes.setdefault((t.title, frozenset()), t)
                else:
                    carry = frozenset(i for i in edge_live if self.a.suppressions[i][5] is None or
                                      self.a.suppressions[i][5].search(self.a.p.demangle(t)))
                    key = (t.title, carry)
                    if key not in nodes:
                        context = 'via=' + ','.join(str(i + 1) for i in sorted(carry))
                        h = self.a.contextual(t, '#' + context, ', '.join(s for s in (t.context, context) if s))
                        nodes[key] = h
                        todo.append((t, h, carry))
                    t = nodes[key]
                out.append(t)
            self.succ[g.title] = out
        return list(nodes.values())

    def compute(self, funcs):
        # Contexts of one bounded source function share its invocation
        # budget even when suppression separates them into different SCCs.
        # Group them for component discovery only; path enumeration still
        # follows actual call edges, not these synthetic grouping edges.
        families = {}
        for f in funcs:
            families.setdefault(self.source_function(f), []).append(f)
        families = {key: members for key, members in families.items()
                    if len(members) > 1 and any(self.a.call_limit(f) is not None for f in members)}

        def component_children(f):
            yield from self.succ[f.title]
            family = families.get(self.source_function(f), ())
            if family:
                if family[0] is f:
                    yield from family[1:]
                else:
                    yield family[0]

        # Tarjan's algorithm, iterative. Components are produced callees first
        index = {}
        low = {}
        onstack = set()
        stack = []
        comps = []
        counter = 0
        for root in funcs:
            if root.title in index:
                continue
            work = [(root, iter(component_children(root)))]
            index[root.title] = low[root.title] = counter
            counter += 1
            stack.append(root)
            onstack.add(root.title)
            while work:
                v, it = work[-1]
                advanced = False
                for w in it:
                    if w.title not in index:
                        index[w.title] = low[w.title] = counter
                        counter += 1
                        stack.append(w)
                        onstack.add(w.title)
                        work.append((w, iter(component_children(w))))
                        advanced = True
                        break
                    elif w.title in onstack:
                        low[v.title] = min(low[v.title], index[w.title])
                if advanced:
                    continue
                work.pop()
                if work:
                    u = work[-1][0]
                    low[u.title] = min(low[u.title], low[v.title])
                if low[v.title] == index[v.title]:
                    members = []
                    while True:
                        w = stack.pop()
                        onstack.discard(w.title)
                        members.append(w)
                        if w is v:
                            break
                    comps.append(members)

        # longest path over the condensed graph, components are callees first
        self.depth = {}
        self.next = {}
        self.recursive = {}
        self.cycle_path = {}
        self.cycles = []
        self.cycle_limits = []
        self.cycle_notes = []
        self.unbounded = set()
        for members in comps:
            titles = set(m.title for m in members)
            # family grouping can join contexts that have no real cycle
            order = self.callees_first(members, titles)
            rec = order is None
            best_exit = (0, None)
            for m in members:
                for t in self.succ[m.title]:
                    if t.title not in titles and self.depth[t.title] > best_exit[0]:
                        best_exit = (self.depth[t.title], t)
            if rec:
                cid = len(self.cycles)
                self.cycles.append(members)
                for m in members:
                    self.recursive[m.title] = cid
                limits = {self.source_function(m): bound for m in members
                          if (bound := self.a.call_limit(m)) is not None}
                self.cycle_limits.append(limits)
                if self.bounds_cover_cycles(members, titles, limits):
                    if self.bounded_paths(members, titles, limits):
                        self.cycle_notes.append('bounded by @StackCallLimit')
                    else:
                        # Between annotated invocations, the remaining graph
                        # is acyclic. It can traverse each uncapped node once.
                        frames = {key: max(m.size for m in members if self.source_function(m) == key)
                                  for key in limits}
                        uncapped = sum(m.size for m in members if self.source_function(m) not in limits)
                        total = sum(limits[k] * frames[k] for k in limits)
                        total += (sum(limits.values()) + 1) * uncapped + best_exit[0]
                        for m in members:
                            self.depth[m.title] = total
                            self.next[m.title] = best_exit[1]
                        self.cycle_notes.append('bounded conservatively by @StackCallLimit; %u bytes' % total)
                    continue
                self.unbounded.add(cid)
                self.cycle_notes.append('UNBOUNDED; each function counted once for the estimate')
                if not self.simple_paths(members, titles):
                    # too big to enumerate paths. A path through the
                    # component can't use more than every function in it once
                    total = sum(m.size for m in members) + best_exit[0]
                    for m in members:
                        self.depth[m.title] = total
                        self.next[m.title] = best_exit[1]
            else:
                for m in order:
                    best = (0, None)
                    for t in self.succ[m.title]:
                        if self.depth[t.title] > best[0]:
                            best = (self.depth[t.title], t)
                    self.depth[m.title] = m.size + best[0]
                    self.next[m.title] = best[1]

    def callees_first(self, members, titles):
        '''members ordered callees first over real call edges, None if they form a cycle'''
        callers = {m.title: [] for m in members}
        pending = {}
        for m in members:
            internal = [t.title for t in self.succ[m.title] if t.title in titles]
            pending[m.title] = len(internal)
            for t in internal:
                callers[t].append(m)
        todo = [m for m in members if pending[m.title] == 0]
        order = []
        while todo:
            m = todo.pop()
            order.append(m)
            for c in callers[m.title]:
                pending[c.title] -= 1
                if pending[c.title] == 0:
                    todo.append(c)
        return order if len(order) == len(members) else None

    @staticmethod
    def source_function(f):
        '''analysis contexts share a bound; compiler-generated symbols remain distinct.
        Keyed by definition too, so same-named file-local functions stay separate'''
        return (f.loc or '', strip_partition(f.title.split('#', 1)[0]))

    def bounds_cover_cycles(self, members, titles, limits):
        '''removing bounded functions must leave an acyclic graph'''
        uncapped = {m.title for m in members if self.source_function(m) not in limits}
        degree = {title: 0 for title in uncapped}
        for title in uncapped:
            for t in self.succ[title]:
                if t.title in uncapped:
                    degree[t.title] += 1
        todo = [title for title, n in degree.items() if n == 0]
        count = 0
        while todo:
            title = todo.pop()
            count += 1
            for t in self.succ[title]:
                if t.title in uncapped:
                    degree[t.title] -= 1
                    if degree[t.title] == 0:
                        todo.append(t.title)
        return count == len(uncapped)

    def bounded_paths(self, members, titles, limits, max_steps=200000):
        '''longest walks with budgets for simultaneously active invocations.
        The uncapped graph is acyclic, so every cycle consumes a budget'''
        keys = sorted(limits)
        positions = {key: i for i, key in enumerate(keys)}
        nodes = {m.title: m for m in members}
        exits = {}
        for m in members:
            exits[m.title] = max(((self.depth[t.title], t) for t in self.succ[m.title] if t.title not in titles),
                                 key=lambda item: item[0], default=(0, None))

        def enter(f, remaining):
            pos = positions.get(self.source_function(f))
            if pos is not None:
                if remaining[pos] == 0:
                    return None
                remaining = remaining[:pos] + (remaining[pos] - 1,) + remaining[pos+1:]
            return (f.title, remaining)

        def children(state):
            return [child for t in self.succ[state[0]] if t.title in titles
                    if (child := enter(t, state[1])) is not None]

        memo = {}
        starts = {}
        steps = 0
        for m in members:
            start = enter(m, tuple(limits[k] for k in keys))
            starts[m.title] = start
            work = [(start, False)]
            while work:
                state, expanded = work.pop()
                if state in memo:
                    continue
                steps += 1
                if steps > max_steps:
                    return False
                next_states = children(state)
                if not expanded:
                    work.append((state, True))
                    work.extend((s, False) for s in next_states if s not in memo)
                    continue
                best, exit_target = exits[state[0]]
                next_state = None
                for s in next_states:
                    if memo[s][0] > best:
                        best, next_state, exit_target = memo[s][0], s, None
                memo[state] = (nodes[state[0]].size + best, next_state, exit_target)

        # Publish only after all starts complete, so fallback remains valid.
        for m in members:
            state = starts[m.title]
            self.depth[m.title] = memo[state][0]
            path = []
            count = 0
            while state is not None:
                count += 1
                if count <= 500:
                    path.append(nodes[state[0]])
                _, state, exit_target = memo[state]
            if count > len(path):
                path.append('<%u additional recursive calls included>' % (count - len(path)))
            self.cycle_path[m.title] = (path, exit_target)
            self.next[m.title] = exit_target
        return True

    def simple_paths(self, members, titles, max_size=16, max_steps=200000):
        '''exact depth from each function in a recursive component, as the
        deepest path that calls each function in it at most once and then
        leaves it. Deeper recursion is not bounded. Returns False if the
        component is too big to enumerate'''
        if len(members) > max_size:
            return False
        inside = {m.title: [t for t in self.succ[m.title] if t.title in titles] for m in members}
        exits = {}
        for m in members:
            best = (0, None)
            for t in self.succ[m.title]:
                if t.title not in titles and self.depth[t.title] > best[0]:
                    best = (self.depth[t.title], t)
            exits[m.title] = best
        results = {}
        steps = 0
        for start in members:
            best = (-1, None, None)
            work = [(start, start.size, [start], iter(inside[start.title]))]
            on_path = {start.title}
            d = start.size + exits[start.title][0]
            best = (d, [start], exits[start.title][1])
            while work:
                v, acc, path, it = work[-1]
                advanced = False
                for w in it:
                    steps += 1
                    if steps > max_steps:
                        return False
                    if w.title in on_path:
                        continue
                    acc2 = acc + w.size
                    path2 = path + [w]
                    d = acc2 + exits[w.title][0]
                    if d > best[0]:
                        best = (d, path2, exits[w.title][1])
                    on_path.add(w.title)
                    work.append((w, acc2, path2, iter(inside[w.title])))
                    advanced = True
                    break
                if not advanced:
                    work.pop()
                    on_path.discard(v.title)
            results[start.title] = best
        for m in members:
            d, path, exit_target = results[m.title]
            self.depth[m.title] = d
            self.cycle_path[m.title] = (path, exit_target)
            self.next[m.title] = exit_target
        return True

    def worst(self, f):
        '''return (depth, path) of the deepest call chain from f'''
        path = []
        x = f
        while x is not None and len(path) < 500:
            if x.title in self.cycle_path:
                members, exit_target = self.cycle_path[x.title]
                path.extend(members)
                path.append('<recursion: %s>' % self.cycle_notes[self.recursive[x.title]])
                x = exit_target
                continue
            path.append(x)
            if x.title in self.recursive:
                path.append('<recursion: %s>' % self.cycle_notes[self.recursive[x.title]])
            x = self.next.get(x.title)
        return self.depth[f.title], path

    def worst_skipping(self, f, skip):
        '''worst() of f, not following its calls to the titles in skip'''
        if not skip or f.title in self.recursive or f.title in self.cycle_path:
            return self.worst(f)
        best, path = 0, []
        for t in self.succ[f.title]:
            if t.title not in skip and self.depth[t.title] > best:
                best, path = self.worst(t)
        return f.size + best, [f] + path

    def reachable(self, roots, skip=None):
        '''unresolved calls, dynamic frames and recursion below roots, not
        following calls listed in skip (caller title -> callee titles)'''
        seen = set()
        todo = list(roots)
        unresolved = set()
        dynamic = []
        cycles = set()
        while todo:
            x = todo.pop()
            if x.title in seen:
                continue
            seen.add(x.title)
            if x.dynamic:
                dynamic.append(x)
            if x.title in self.recursive:
                cycles.add(self.recursive[x.title])
            unresolved |= self.a.unresolved[x.title]
            omit = skip.get(x.title, ()) if skip else ()
            todo.extend(t for t in self.succ[x.title] if t.title not in omit)
        return unresolved, dynamic, cycles


def parse_threads_txt(fname):
    threads = []
    with open(fname) as f:
        for line in f:
            m = re.match(r'^(\S+)\s+PRI=\s*\d+\s+sp=\S+\s+STACK=\s*(\d+)/\s*(\d+)', line)
            if m:
                threads.append((m.group(1), int(m.group(3)), int(m.group(3)) - int(m.group(2))))
    return threads


def load_suppressions(fname):
    '''lines of "[threads] caller regex -> callee regex [leaf]  # reason" for
    call edges known to be impossible. The optional thread list limits the
    threads it applies to, "[!main]" means every thread except main. With
    "leaf" the callee's own frame is kept but its calls are not followed.
    "via ancestor regex" limits a rule to calls below matching ancestors.
    "via caller -> callee" requires the specified call edge on the stack.
    "through regex" limits propagation to the listed intermediate methods'''
    result = []
    with open(fname) as f:
        for n, line in enumerate(f, 1):
            line = line.split('#', 1)[0].strip()
            if not line:
                continue
            scope = None
            leaf = False
            if line.endswith(' leaf'):
                leaf = True
                line = line[:-len(' leaf')].rstrip()
            via = None
            through = None
            if ' via ' in line:
                line, via = line.split(' via ', 1)
                if ' through ' in via:
                    via, through = via.split(' through ', 1)
                if not via.strip() or (through is not None and not through.strip()):
                    sys.exit('%s:%u: empty ancestor or intermediate regex' % (fname, n))
            m = re.match(r'^\[(!?)([^\]]+)\]\s*(.*)$', line)
            if m:
                scope = (m.group(1) == '!', set(k.strip() for k in m.group(2).split(',')))
                line = m.group(3)
            if '->' not in line:
                sys.exit('%s:%u: expected "caller -> callee"' % (fname, n))
            a, b = line.split('->', 1)
            result.append((scope, a.strip(), b.strip(), leaf, via, through))
    return result


def load_external_annotations(fname, tag):
    '''comment annotations for ELF-only functions whose definitions have no
    source location: "# @tag: N demangled-function-regex"'''
    result = []
    with open(fname) as f:
        for n, line in enumerate(f, 1):
            if not re.match(r'^\s*#\s*@%s:' % tag, line):
                continue
            m = re.fullmatch(r'\s*#\s*@%s:\s*([1-9][0-9]*)\s+(.+?)\s*' % tag, line)
            if not m:
                raise ValueError('%s:%u: external @%s needs a positive integer and function regex' %
                                 (fname, n, tag))
            try:
                result.append((re.compile(m.group(2)), int(m.group(1))))
            except re.error as e:
                raise ValueError('%s:%u: invalid @%s regex: %s' % (fname, n, tag, e)) from e
    return result


def context_size(classes, builddir):
    '''stack used by a preempted thread's saved contexts, as in ChibiOS
    PORT_WA_CTX_SIZE. Interrupt handlers run on their own stack, so the
    PORT_INT_REQUIRED_STACK part of a working area is spare. None if the
    sizes aren't in the DWARF'''
    sizes = classes.struct_sizes
    if not all(n in sizes for n in THREAD_STRUCTS):
        return None
    simplified = False
    hwdef_h = os.path.join(builddir, 'hwdef.h')
    if os.path.exists(hwdef_h):
        with open(hwdef_h) as f:
            simplified = re.search(r'^#define CORTEX_SIMPLIFIED_PRIORITY\s+(TRUE|1)\b', f.read(), re.M) is not None
    return sizes['port_intctx'] + sizes['port_extctx'] * (1 if simplified else 2)


def guard_page_size(builddir):
    hwdef_h = os.path.join(builddir, 'hwdef.h')
    if os.path.exists(hwdef_h):
        with open(hwdef_h) as f:
            if re.search(r'^#define PORT_ENABLE_GUARD_PAGES\s+(TRUE|1)\b', f.read(), re.M):
                return 32
    return 0


def static_allocations(prog, classes, reserved):
    '''usable stack sizes of threads with statically allocated stacks'''
    result = {}
    if reserved is None:
        return result
    # ChibiOS places the aligned thread structure above non-main stacks.
    overhead = ((classes.struct_sizes['ch_thread'] + 7) & ~7) + reserved
    for key, sym in THREAD_WORKING_AREAS.items():
        v = prog.sym_values.get(sym)
        if v is not None and v[1] > overhead:
            result[key] = v[1] - overhead
    base = prog.sym_values.get('__main_thread_stack_base__')
    end = prog.sym_values.get('__main_thread_stack_end__')
    if base is not None and end is not None and end[0] - base[0] > reserved:
        result['main'] = end[0] - base[0] - reserved
    return result


def runtime_allocation(requested, classes, reserved):
    '''usable stack in a ChibiOS THD_WORKING_AREA_SIZE allocation'''
    thread = classes.struct_sizes['ch_thread']
    total = thread + reserved + requested + THREAD_INTERRUPT_SPARE
    total = (total + THREAD_STACK_ALIGNMENT - 1) & ~(THREAD_STACK_ALIGNMENT - 1)
    overhead = ((thread + THREAD_STACK_ALIGNMENT - 1) & ~(THREAD_STACK_ALIGNMENT - 1)) + reserved
    return total - overhead


def direct_thread_sizes(srcroot, builddir):
    '''requested sizes for direct ChibiOS thread_create_alloc sites'''
    hwdefs = {}
    hwdef_h = os.path.join(builddir, 'hwdef.h')
    if os.path.exists(hwdef_h):
        with open(hwdef_h) as source_file:
            hwdefs = source_integer_definitions(source_file.read())
    result = {}
    for key, (macro, path) in DIRECT_THREAD_STACKS.items():
        definitions = {}
        try:
            with open(os.path.join(srcroot, path)) as source_file:
                definitions = source_integer_definitions(source_file.read())
        except OSError:
            pass
        # Generated hwdef values override defaults protected by #ifndef.
        definitions.update(hwdefs)
        sizes = integer_expression(macro, definitions)
        if sizes is not None:
            result[key] = min(sizes)
    return result


def thread_key(name):
    for pattern, key in THREAD_NAME_MAP:
        if re.match(pattern, name):
            return key
    # @SYS/threads.txt prints names with %-13.13s.
    return name[:13]


def split_arguments(text):
    '''split a C++ argument list without splitting nested expressions'''
    result = []
    start = 0
    level = 0
    quote = None
    escaped = False
    for i, char in enumerate(text):
        if quote is not None:
            if escaped:
                escaped = False
            elif char == '\\':
                escaped = True
            elif char == quote:
                quote = None
        elif char in ('"', "'"):
            quote = char
        elif char in '([{':
            level += 1
        elif char in ')]}':
            level -= 1
        elif char == ',' and level == 0:
            result.append(text[start:i].strip())
            start = i + 1
    result.append(text[start:].strip())
    return result


def thread_create_arguments(statement):
    m = re.search(r'\bhal\.scheduler\s*->\s*thread_create\s*\(', statement)
    if m is None:
        return None
    start = m.end()
    level = 1
    quote = None
    escaped = False
    for i in range(start, len(statement)):
        char = statement[i]
        if quote is not None:
            if escaped:
                escaped = False
            elif char == '\\':
                escaped = True
            elif char == quote:
                quote = None
        elif char in ('"', "'"):
            quote = char
        elif char == '(':
            level += 1
        elif char == ')':
            level -= 1
            if level == 0:
                return split_arguments(statement[start:i])
    return []


def integer_expression(expr, definitions):
    '''evaluate a side-effect-free integer constant expression'''
    binary = {ast.Add: lambda a, b: a + b, ast.Sub: lambda a, b: a - b,
              ast.Mult: lambda a, b: a * b, ast.FloorDiv: lambda a, b: a // b,
              ast.Div: lambda a, b: a // b, ast.Mod: lambda a, b: a % b,
              ast.LShift: lambda a, b: a << b, ast.RShift: lambda a, b: a >> b,
              ast.BitOr: lambda a, b: a | b, ast.BitAnd: lambda a, b: a & b,
              ast.BitXor: lambda a, b: a ^ b}
    unary = {ast.UAdd: lambda a: a, ast.USub: lambda a: -a, ast.Invert: lambda a: ~a}

    def evaluate(node, active):
        if isinstance(node, ast.Constant) and isinstance(node.value, int):
            return {node.value}
        if isinstance(node, ast.Name) and node.id not in active:
            values = set()
            for value in definitions.get(node.id, ()):
                values.update(parse(value, active | {node.id}))
            return values
        if isinstance(node, ast.BinOp) and type(node.op) in binary:
            left = evaluate(node.left, active)
            right = evaluate(node.right, active)
            division = isinstance(node.op, (ast.Div, ast.FloorDiv, ast.Mod))
            return {binary[type(node.op)](a, b) for a in left for b in right if not (b == 0 and division)}
        if isinstance(node, ast.UnaryOp) and type(node.op) in unary:
            return {unary[type(node.op)](a) for a in evaluate(node.operand, active)}
        return set()

    def parse(value, active):
        value = re.sub(r'(?<=\d)[uUlL]+\b', '', value)
        value = re.sub(r'\b(?:uint(?:8|16|32|64)_t|int(?:8|16|32|64)_t|size_t)\s*\(', '(', value)
        try:
            return evaluate(ast.parse(value, mode='eval').body, active)
        except SyntaxError:
            return set()

    values = parse(expr, set())
    return values or None


def source_integer_definitions(text):
    result = {}
    for name, value in re.findall(r'^\s*#\s*define\s+([A-Za-z_]\w*)\s+([^\n/]+)', text, re.M):
        result.setdefault(name, []).append(value.strip())
    pattern = (r'\b(?:static\s+)?(?:constexpr\s+)?const\s+[A-Za-z_:][\w:<>]*\s+'
               r'([A-Za-z_]\w*)\s*=\s*([^;]+);')
    for name, value in re.findall(pattern, text):
        result.setdefault(name, []).append(value.strip())
    return result


def thread_create_statement(analyser, path, lineno):
    lines = []
    for n in range(max(1, lineno - 11), lineno):
        line = analyser.source_line(path, n)
        if line is not None:
            lines.append(line)
    statement = ''.join(lines).rsplit(';', 1)[-1]
    for n in range(lineno, lineno + 12):
        line = analyser.source_line(path, n)
        if line is None:
            break
        statement += line
        if ';' in line:
            break
    return statement


def registered_threads(analyser):
    '''map compiled thread_create sites to entries and requested stack sizes'''
    wrappers = [(f, analyser.p.demangle(f)) for f in analyser.p.all_funcs()
                if 'method_wrapper' in analyser.p.demangle(f)]
    entries = {}
    allocations = {}
    errors = []
    seen_sites = set()
    for f in analyser.p.all_funcs():
        for _, loc in f.edges:
            m = re.match(r'(.*):([0-9]+):[0-9]+$', loc)
            if m is None or loc in seen_sites:
                continue
            seen_sites.add(loc)
            path, lineno = m.group(1), int(m.group(2))
            statement = thread_create_statement(analyser, path, lineno)
            args = thread_create_arguments(statement)
            if args is None:
                continue
            site = '%s:%u' % (path, lineno)
            if len(args) != 5:
                errors.append('%s: cannot parse thread_create arguments' % site)
                continue
            tm = re.search(r'thread_create\s*\(\s*FUNCTOR_BIND(?:_MEMBER)?\s*\('
                           r'\s*(?:this\s*,\s*)?&([A-Za-z_][A-Za-z0-9_:]*)\s*,\s*void\s*\)'
                           r'\s*,', statement)
            if tm is None:
                errors.append('%s: cannot determine thread entry from %s' % (site, args[0]))
                continue
            method = tm.group(1)
            # the registration may omit the enclosing namespace
            marker = re.compile(r'&(?:[A-Za-z_]\w*::)*' + re.escape(method) + '>')
            matches = [wrapper for wrapper, demangled in wrappers if marker.search(demangled)]
            nm = re.fullmatch(r'"([^"]+)"', args[1])
            if nm is not None:
                name = thread_key(nm.group(1))
            else:
                explicit = {key for key, pattern in THREAD_ENTRIES
                            if any(re.search(pattern, analyser.p.demangle(wrapper)) for wrapper in matches)}
                if len(explicit) != 1:
                    errors.append('%s: cannot determine thread name from %s' % (site, args[1]))
                    continue
                name = explicit.pop()
            if matches:
                entries.setdefault(name, set()).update(matches)
            source = analyser.source_line(path, 1)
            fullpath = path if os.path.isabs(path) else os.path.join(analyser.srcroot, path)
            try:
                with open(fullpath) as source_file:
                    source = ''.join(source_file.readlines()[:lineno])
            except OSError:
                source = source or ''
            sizes = integer_expression(args[2], source_integer_definitions(source))
            if sizes is None:
                errors.append('%s: cannot determine stack size from %s' % (site, args[2]))
            else:
                size = min(sizes)
                allocations[name] = min(size, allocations.get(name, size))
    return ({name: sorted(matches, key=lambda f: f.title) for name, matches in entries.items()},
            allocations, errors)


def registered_thread_entries(analyser):
    return registered_threads(analyser)[0]


def main():
    parser = argparse.ArgumentParser(description='static stack usage analysis for ChibiOS firmware')
    parser.add_argument('builddir', help='board build directory, e.g. build/CubeOrange')
    parser.add_argument('--elf', help='firmware ELF built with -g, for virtual calls, callbacks and '
                        'functions without call graph info')
    parser.add_argument('--srcroot', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
    parser.add_argument('--threads', help='@SYS/threads.txt from the vehicle, for stack sizes and runtime use')
    parser.add_argument('--functors', choices=['none', 'all'], default='none',
                        help='resolve unknown Functor calls to all method wrappers (an upper bound)')
    parser.add_argument('--cut', action='append', default=None,
                        help='regex of functions whose calls are not followed (default: panic paths)')
    parser.add_argument('--path', action='append', default=[], help='show the deepest path for these threads')
    parser.add_argument('--unresolved', type=int, default=0, help='list this many unresolved calls per thread')
    parser.add_argument('--recursion', action='store_true', help='list recursive cycles reached by threads')
    default_suppressions = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'stack_analysis_suppressions.txt')
    parser.add_argument('--suppressions', default=default_suppressions,
                        help='file of call edges known to be impossible')
    parser.add_argument('--check', action='store_true',
                        help='fail on stack overflow, missing stack data or recursion without source bounds')
    parser.add_argument('--margin', type=int, default=0, help='required free stack in bytes for --check')
    parser.add_argument('--cxxfilt', default='arm-none-eabi-c++filt')
    args = parser.parse_args()

    ci_files = glob.glob(os.path.join(args.builddir, '**', '*.ci'), recursive=True)
    if not ci_files:
        sys.exit('no .ci files found below %s, see --help for build flags' % args.builddir)
    dump_files = glob.glob(os.path.join(args.builddir, '**', '*i.cgraph'), recursive=True)

    if args.elf and not os.path.exists(args.elf):
        parser.error('%s does not exist' % args.elf)
    prog = Program(args.cxxfilt)
    prog.lto = any(tu_of(f) == 'LTO' for f in ci_files)
    classes = ClassModel()
    if args.elf:
        classes.load(args.elf, args.elf + '.classes.json')
    if classes.cu_names:
        # only use call graph info for sources linked into this firmware
        def linked(fname):
            tu = tu_of(fname)
            return tu == 'LTO' or normalise_path(tu) in classes.cu_names
        skipped = [f for f in ci_files if not linked(f)]
        ci_files = [f for f in ci_files if linked(f)]
        dump_files = [f for f in dump_files if linked(f)]
        if skipped:
            print('ignoring %u .ci files for sources not linked into the firmware' % len(skipped))
    if args.elf:
        # LTO partitions are named after their link output; drop other firmware's
        stem = os.path.basename(args.elf) + '.'
        lto = [f for f in ci_files + dump_files if tu_of(f) == 'LTO']
        foreign = {f for f in lto if not os.path.basename(f).startswith(stem)}
        if foreign:
            print('ignoring %u LTO graph files from other firmware' % len(foreign))
            ci_files = [f for f in ci_files if f not in foreign]
            dump_files = [f for f in dump_files if f not in foreign]
        newer = graph_files_newer_than_elf(ci_files + dump_files, args.elf)
        if newer:
            parser.error('%u call graph files are newer than %s; rebuild this firmware before analysing it' %
                         (len(newer), args.elf))
    if args.check and not dump_files:
        parser.error('--check needs the IPA call graph dumps; see --help for build flags')
    if args.check:
        linked_units = classes.cu_names.union(tu_of(f) for f in ci_files)
        missing = {tu for tu in linked_units if tu.endswith(('.cpp', '.cc', '.cxx', '.C'))}
        missing.difference_update(tu_of(f) for f in dump_files)
        if missing:
            parser.error('missing IPA call graph dumps for ' + ', '.join(sorted(missing)))
        if not prog.lto:
            missing = {tu for tu in classes.cu_names if tu.endswith(('.cpp', '.cc', '.cxx', '.C'))}
            missing.difference_update(tu_of(f) for f in ci_files)
            if missing:
                parser.error('missing .ci call graphs for ' + ', '.join(sorted(missing)))
    try:
        prog.load_ci(ci_files)
        prog.load_cgraph_dumps(dump_files)
    except ValueError as e:
        parser.error(str(e))
    if args.elf:
        prog.load_elf(args.elf)
        removed = prog.remove_unlinked()
        if removed:
            print('ignoring %u functions not in the firmware' % removed)
        prog.add_elf_funcs()
    prog.demangle_all()

    ctx = context_size(classes, args.builddir) if args.elf else None
    if ctx is not None:
        # the context __port_switch saves is part of ctx
        for f in prog.all_funcs():
            if f.name == '__port_switch':
                f.size = 0
    suppressions = load_suppressions(args.suppressions) if os.path.exists(args.suppressions) else []
    call_limits = []
    dynamic_limits = []
    try:
        if os.path.exists(args.suppressions):
            call_limits = load_external_annotations(args.suppressions, 'StackCallLimit')
            dynamic_limits = load_external_annotations(args.suppressions, 'StackDynamicMax')
        a = Analyser(prog, classes, os.path.abspath(args.srcroot), os.path.abspath(args.builddir),
                     args.cut if args.cut is not None else DEFAULT_CUT, args.functors, suppressions, call_limits,
                     dynamic_limits)
    except ValueError as e:
        parser.error(str(e))
    reserved = None if ctx is None else ctx + guard_page_size(args.builddir)
    allocs = static_allocations(prog, classes, reserved)
    if ctx is not None:
        print('stack sizes exclude %u bytes for saved contexts' % ctx)

    entries = {}
    for key, pattern in THREAD_ENTRIES:
        r = re.compile(pattern)
        matches = [f for f in prog.all_funcs() if r.search(prog.demangle(f))]
        if matches:
            entries[key] = matches
    runtime_entries, runtime_sizes, registration_errors = registered_threads(a)
    runtime_sizes.update(direct_thread_sizes(a.srcroot, args.builddir))
    for key, matches in runtime_entries.items():
        known = {f.title for f in entries.get(key, ())}
        entries.setdefault(key, []).extend(f for f in matches if f.title not in known)
    if reserved is not None and 'ch_thread' in classes.struct_sizes:
        for key, size in runtime_sizes.items():
            allocs[key] = runtime_allocation(size, classes, reserved)
    how = {}
    for h, n in a.site_info.values():
        how[h] = how.get(h, 0) + 1
    allf = prog.all_funcs()
    print('%u functions (%u from ELF only), %u .ci files, %u cgraph dumps' %
          (len(allf), sum(1 for f in allf if f.origin == 'elf'), len(ci_files), len(dump_files)))
    print('indirect call sites: %u (%s)' % (len(a.site_info), ' '.join('%s=%u' % kv for kv in sorted(how.items()))))
    missing = sum(1 for us in a.unresolved.values() for loc, why in us if why.startswith('missing'))
    print('direct calls to functions not found: %u' % missing)

    rows = []
    if args.threads:
        for name, total, used in parse_threads_txt(args.threads):
            key = thread_key(name)
            if reserved is not None and key != 'ISR':
                total -= reserved
            rows.append((name, key, total, used))
    else:
        rows = [(k, k, None, None) for k in entries]
    # threads absent from the snapshot keep their recursion and frame checks
    for key in list(allocs) + sorted(entries):
        if not any(k == key for _, k, _, _ in rows):
            rows.append((key, key, None, None))

    prefix = {}
    for key, patterns in THREAD_PREFIX.items():
        for pattern in patterns:
            r = re.compile(pattern)
            matches = [f for f in prog.all_funcs() if r.search(prog.demangle(f))]
            if matches:
                prefix.setdefault(key, []).append(max(matches, key=lambda f: f.size))

    print('%-14s %6s %7s %7s %7s %8s %s' % ('thread', 'alloc', 'runtime', 'static', 'margin',
                                            'unresolv', 'entry'))
    failures = []
    incomplete = list(registration_errors)
    unbounded_recursion = {}
    unbounded_dynamic = {}
    checked = 0
    for name, key, total, used in rows:
        if key == 'ISR':
            # interrupts run on their own stack, which isn't analysed
            print('%-14s %6s %7s %7s %7s %8s %s' % (name, total, used, '', '', '', 'interrupt stack, not analysed'))
            continue
        if key in allocs:
            total = allocs[key]
        roots = entries.get(key)
        if roots is None:
            print('%-14s %6s %7s %7s %7s %8s %s' % (name, total or '', used if used is not None else '', '?', '', '',
                                                    'no entry point known'))
            if total is not None:
                incomplete.append('%s: no entry point found' % name)
            continue
        if total is None:
            incomplete.append('%s: stack size unknown' % name)
        try:
            v = a.variant(name, key)
        except ValueError as e:
            parser.error(str(e))
        f = max(roots, key=lambda r: v.depth[r.title])
        depth, path = v.worst(f)
        pkey = 'functor' if 'method_wrapper' in prog.demangle(f) else key
        levels = prefix.get(pkey, [])
        depth += sum(lv.size for lv in levels)
        path = levels + path
        # the trampoline calls this thread's entry, not other threads' callbacks
        skip = {lv.title: a.callback_succ[lv.title] for lv in levels} if pkey == 'functor' else {}
        # callers of the entry points make other calls of their own
        above = 0
        for i, lv in enumerate(levels):
            d, p = v.worst_skipping(lv, skip.get(lv.title))
            if above + d > depth:
                depth = above + d
                path = levels[:i] + p
            above += lv.size
        unresolved, dynamic, cycles = v.reachable(roots + levels, skip)
        required = max(depth, used or 0)
        margin = '' if total is None else str(total - required)
        # a cycle or a dynamic frame needs a bound even if the stack size is unknown
        for c in cycles & v.unbounded:
            members = v.cycles[c]
            signature = tuple(sorted({v.source_function(m) for m in members}))
            if signature not in unbounded_recursion:
                unbounded_recursion[signature] = (set(), {v.source_function(m): m for m in members})
            unbounded_recursion[signature][0].add(name)
        for x in dynamic:
            unbounded_dynamic.setdefault(v.source_function(x), (set(), x))[0].add(name)
        if total is not None:
            checked += 1
            if required + args.margin > total:
                failures.append((name, total, required, path))
        flags = []
        if dynamic:
            flags.append('dynamic frames')
        if cycles:
            flags.append('recursion')
        flagstr = ' (%s)' % ', '.join(flags) if flags else ''
        print('%-14s %6s %7s %7u %7s %8u %s%s' % (name, total or '', used if used is not None else '',
                                                  depth, margin, len(unresolved), prog.demangle(f)[:48], flagstr))
        if name in args.path or key in args.path:
            for p in path:
                if isinstance(p, str):
                    print('        %s' % p)
                else:
                    print('    %6u %s  %s' % (p.size, prog.describe(p)[:140], p.loc))
        if args.unresolved:
            for loc, why in sorted(unresolved)[:args.unresolved]:
                print('        %s: %s' % (why, loc))
        if args.recursion:
            for c in sorted(cycles):
                members = v.cycles[c]
                print('        recursion: %s; %u functions, %u bytes: %s' %
                      (v.cycle_notes[c], len(members), sum(m.size for m in members),
                       ', '.join(prog.demangle(m)[:40] for m in members[:6])))

    for i, (scope, caller, callee, leaf, via, through) in enumerate(suppressions):
        if i not in a.suppressed:
            print('unused suppression: %s -> %s' % (caller, callee))

    if args.check:
        if not args.elf:
            incomplete.append('--check needs --elf for stack sizes')
        elif not allocs:
            incomplete.append('no thread stack sizes found in the ELF')
        for key, sym in THREAD_WORKING_AREAS.items():
            if sym in prog.sym_values and key not in allocs:
                incomplete.append('%s: stack size unknown, %s missing from DWARF' % (key, '/'.join(THREAD_STRUCTS)))
        # Unresolved calls are reported separately. A recursive cycle or
        # dynamic frame without a bound cannot pass --check.
        print('checked %u threads with known stack sizes, %u can overflow' % (checked, len(failures)))
        for msg in incomplete:
            print('INCOMPLETE: %s' % msg)
        for signature, (threads, members) in sorted(unbounded_recursion.items()):
            print('UNBOUNDED RECURSION: %s; add @StackCallLimit bounds covering every cycle:' %
                  ', '.join(sorted(threads)))
            for sym in signature:
                m = members[sym]
                bound = a.call_limit(m)
                note = 'max simultaneous calls %u' % bound if bound is not None else 'no source bound'
                print('        %s  %s (%s)' % (prog.demangle(m), m.loc, note))
        for sym, (threads, f) in sorted(unbounded_dynamic.items()):
            print('DYNAMIC FRAME: %s; add @StackDynamicMax: N bytes to %s  %s' %
                  (', '.join(sorted(threads)), prog.demangle(f), f.loc))
        for name, total, depth, path in failures:
            print('STACK OVERFLOW: %s needs up to %u bytes of its %u byte stack, deepest path:' % (name, depth, total))
            for p in path:
                if isinstance(p, str):
                    print('           %s' % p)
                else:
                    print('    %6u %s' % (p.size, prog.describe(p)[:140]))
        if failures or incomplete or unbounded_recursion or unbounded_dynamic:
            sys.exit(1)


if __name__ == '__main__':
    main()
