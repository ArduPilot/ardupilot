#!/usr/bin/env python3
'''
List the parameters a firmware build has by walking its AP_Param var_info
tables in the ELF, without running it.

The top-level AP_Param::Info table is found by symbol (e.g.
AP_Periph_FW::var_info or Copter::var_info) and every group under it is
followed, giving the same names the firmware reports.  Groups whose table is
chosen at run time (AP_PARAM_FLAG_INFO_POINTER, e.g. sensor backends) and
parameters scripts add at run time cannot be listed; the prefixes of the
former are reported instead.

  param_names_from_elf.py build/BotBloxDroneNet/bin/AP_Periph
  param_names_from_elf.py ELF --filter-pdef apm.pdef.json --output filtered.json --keep WEB_

AP_FLAKE8_CLEAN
'''

import argparse
import json
import struct
import sys

# AP_Param.h
AP_PARAM_NONE = 0
AP_PARAM_VECTOR3F = 5
AP_PARAM_GROUP = 6
AP_PARAM_FLAG_INFO_POINTER = 1 << 4
AP_PARAM_FLAG_HIDDEN = 1 << 6

TOP_LEVEL_CLASSES = ['AP_Periph_FW', 'Copter', 'Plane', 'Rover', 'Sub', 'Tracker', 'Blimp']

# e_machine: relocation type whose value is the addend (position-independent pointers)
RELATIVE_RELOCS = {
    62: 8,       # EM_X86_64: R_X86_64_RELATIVE
    183: 1027,   # EM_AARCH64: R_AARCH64_RELATIVE
    40: 23,      # EM_ARM: R_ARM_RELATIVE
    3: 8,        # EM_386: R_386_RELATIVE
}

PT_LOAD = 1
SHT_SYMTAB = 2
SHT_RELA = 4


class ELFFile:
    '''
    the little of an ELF file this needs: loadable segments, symbols and
    RELA relocations.  Its own reader, so the build needs no extra Python
    module
    '''

    def __init__(self, f):
        self.data = f.read()
        if self.data[:4] != b'\x7fELF':
            raise ValueError("not an ELF file")
        self.elfclass = 64 if self.data[4] == 2 else 32
        self.little_endian = self.data[5] == 1
        e = '<' if self.little_endian else '>'
        self.e = e
        wide = self.elfclass == 64
        (_type, self.e_machine, _version, _entry, phoff, shoff, _flags, _ehsize, phentsize, phnum,
         shentsize, shnum, _shstrndx) = self.unpack('HHIQQQIHHHHHH' if wide else 'HHIIIIIHHHHHH', 16)
        self.segments = []
        for i in range(phnum):
            if wide:
                ptype, _f, offset, vaddr, _p, filesz, memsz, _a = self.unpack('IIQQQQQQ', phoff + i * phentsize)
            else:
                ptype, offset, vaddr, _p, filesz, memsz, _f, _a = self.unpack('IIIIIIII', phoff + i * phentsize)
            if ptype == PT_LOAD:
                self.segments.append((vaddr, filesz, memsz, self.data[offset:offset + filesz]))
        # (type, offset, size, link, entsize)
        self.sections = []
        for i in range(shnum):
            if wide:
                h = self.unpack('IIQQQQIIQQ', shoff + i * shentsize)
            else:
                h = self.unpack('IIIIIIIIII', shoff + i * shentsize)
            self.sections.append((h[1], h[4], h[5], h[6], h[9]))

    def unpack(self, fmt, offset):
        return struct.unpack_from(self.e + fmt, self.data, offset)

    def symbols(self):
        '''(name, value, size) of every symbol in the symbol table'''
        for (stype, offset, size, link, entsize) in self.sections:
            if stype != SHT_SYMTAB:
                continue
            strtab = self.sections[link][1]
            for ofs in range(offset, offset + size, entsize):
                if self.elfclass == 64:
                    name, _info, _other, _shndx, value, symsize = self.unpack('IBBHQQ', ofs)
                else:
                    name, value, symsize, _info, _other, _shndx = self.unpack('IIIBBH', ofs)
                end = self.data.index(b'\0', strtab + name)
                yield self.data[strtab + name:end].decode('ascii', 'replace'), value, symsize

    def relative_relocs(self):
        '''{address: value} of the pointers the loader fills in'''
        rtype = RELATIVE_RELOCS.get(self.e_machine)
        out = {}
        for (stype, offset, size, _link, entsize) in self.sections:
            if stype != SHT_RELA or rtype is None:
                continue
            for ofs in range(offset, offset + size, entsize):
                if self.elfclass == 64:
                    r_offset, info, addend = self.unpack('QQq', ofs)
                    t = info & 0xffffffff
                else:
                    r_offset, info, addend = self.unpack('IIi', ofs)
                    t = info & 0xff
                if t == rtype:
                    out[r_offset] = addend
        return out


class ELFMemory:
    '''read the initial contents of the program's memory'''

    def __init__(self, elf):
        self.elf = elf
        self.ptr_size = 8 if elf.elfclass == 64 else 4
        self.endian = '<' if elf.little_endian else '>'
        self.segments = elf.segments
        self.relocs = elf.relative_relocs()

    def read(self, addr, size):
        for (vaddr, filesz, memsz, data) in self.segments:
            if vaddr <= addr and addr + size <= vaddr + memsz:
                ofs = addr - vaddr
                if ofs + size <= filesz:
                    return data[ofs:ofs+size]
                # zero-initialised memory (.bss)
                return bytes(size)
        raise ValueError(f"address 0x{addr:x} is not in the image")

    def pointer(self, addr):
        if addr in self.relocs:
            return self.relocs[addr]
        fmt = 'Q' if self.ptr_size == 8 else 'I'
        return struct.unpack(self.endian + fmt, self.read(addr, self.ptr_size))[0]

    def string(self, addr):
        out = b''
        while True:
            c = self.read(addr + len(out), 1)
            if c == b'\0':
                return out.decode('ascii')
            out += c


class VarInfoWalker:
    '''walk AP_Param::Info and AP_Param::GroupInfo tables'''

    def __init__(self, elf):
        self.mem = ELFMemory(elf)
        p = self.mem.ptr_size
        # GroupInfo { name; offset; union; uint16 flags; uint8 idx; uint8 type; }
        # Info      { name; ptr;    union; uint16 flags; uint16 key; uint8 type; }
        self.group_size = self.aligned(3 * p + 4)
        self.info_size = self.aligned(3 * p + 5)
        self.names = []
        self.dynamic = []

    def aligned(self, n):
        p = self.mem.ptr_size
        return (n + p - 1) // p * p

    def fields(self, addr, info):
        '''name, union pointer, flags and type of one table entry'''
        m = self.mem
        p = m.ptr_size
        name_ptr = m.pointer(addr)
        union = m.pointer(addr + 2 * p)
        if info:
            flags, _key, ptype = struct.unpack(m.endian + 'HHB', m.read(addr + 3 * p, 5))
        else:
            flags, _idx, ptype = struct.unpack(m.endian + 'HBB', m.read(addr + 3 * p, 4))
        name = m.string(name_ptr) if name_ptr else ''
        return name, union, flags, ptype

    def add(self, name, ptype, flags):
        if flags & AP_PARAM_FLAG_HIDDEN:
            return
        if ptype == AP_PARAM_VECTOR3F:
            self.names.extend([name + '_X', name + '_Y', name + '_Z'])
        else:
            self.names.append(name)

    def group_table(self, union, flags):
        '''the GroupInfo table a group entry refers to, or None if chosen at run time'''
        if flags & AP_PARAM_FLAG_INFO_POINTER:
            # address of a variable holding the table pointer
            return self.mem.pointer(union) or None
        return union

    def walk_group(self, prefix, addr, depth=0):
        if depth > 10:
            raise ValueError(f"group nesting too deep at {prefix}")
        while True:
            name, union, flags, ptype = self.fields(addr, info=False)
            if ptype == AP_PARAM_NONE:
                return
            if ptype == AP_PARAM_GROUP:
                table = self.group_table(union, flags)
                if table is None:
                    self.dynamic.append(prefix + name)
                else:
                    self.walk_group(prefix + name, table, depth + 1)
            else:
                self.add(prefix + name, ptype, flags)
            addr += self.group_size

    def walk(self, addr, count):
        for i in range(count):
            entry = addr + i * self.info_size
            name, union, flags, ptype = self.fields(entry, info=True)
            if ptype == AP_PARAM_NONE:
                return
            if ptype == AP_PARAM_GROUP:
                table = self.group_table(union, flags)
                if table is None:
                    self.dynamic.append(name)
                else:
                    self.walk_group(name, table)
            else:
                self.add(name, ptype, flags)


def find_top_level(elf, symbol_class):
    classes = [symbol_class] if symbol_class else TOP_LEVEL_CLASSES
    wanted = {f'_ZN{len(c)}{c}8var_infoE': c for c in classes}
    for (name, value, size) in elf.symbols():
        if name in wanted:
            return wanted[name], value, size
    sys.exit(f"no top-level var_info found for {', '.join(classes)}")


def under_prefix(name, prefix):
    '''name is in the group at prefix; MAV1 is followed by _RAW_SENS, not 0_RAW_SENS'''
    if not name.startswith(prefix):
        return False
    rest = name[len(prefix):]
    return not (prefix[-1:].isdigit() and rest[:1].isdigit())


def filter_pdef(pdef, names, dynamic):
    '''keep the documentation of parameters the firmware has'''
    have = set(names)
    out = {}
    for group, params in pdef.items():
        if group == 'json':
            out[group] = params
            continue
        kept = {n: d for n, d in params.items()
                if n in have or any(under_prefix(n, p) for p in dynamic)}
        if kept:
            out[group] = kept
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('elf')
    parser.add_argument('--class', dest='symbol_class', help='class holding the top-level var_info')
    parser.add_argument('--filter-pdef', help='apm.pdef.json to reduce to the parameters found')
    parser.add_argument('--output', help='where to write the filtered apm.pdef.json')
    parser.add_argument('--keep', action='append', default=[],
                        help='also keep documentation under this prefix, e.g. for parameters a script adds')
    args = parser.parse_args()

    with open(args.elf, 'rb') as f:
        elf = ELFFile(f)
        cls, addr, size = find_top_level(elf, args.symbol_class)
        walker = VarInfoWalker(elf)
        if size % walker.info_size != 0:
            sys.exit(f"{cls}::var_info is {size} bytes, not a multiple of the {walker.info_size} byte entry")
        walker.walk(addr, size // walker.info_size)

    if args.filter_pdef:
        with open(args.filter_pdef) as f:
            pdef = json.load(f)
        filtered = filter_pdef(pdef, walker.names, walker.dynamic + args.keep)
        with open(args.output, 'w') as f:
            json.dump(filtered, f, separators=(',', ':'), sort_keys=True)
        count = sum(len(v) for k, v in filtered.items() if k != 'json')
        print(f"{cls}: kept {count} documented parameters", file=sys.stderr)
        return

    for name in walker.names:
        print(name)
    for prefix in walker.dynamic:
        print(f"# run-time group: {prefix}*")
    print(f"{cls}: {len(walker.names)} parameters, {len(walker.dynamic)} run-time groups", file=sys.stderr)


if __name__ == '__main__':
    main()
