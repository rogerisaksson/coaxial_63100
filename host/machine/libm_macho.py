"""MuJoCo's libm imports bound on macOS: its Mach-O image's symbol pointers written with ours.

    libm_macho.bound(folder, {'sin': address, ...})     # [names] now the robot's in libmujoco there

A Mach-O image calls another's function through a pointer in its __got or __la_symbol_ptr section; the indirect
symbol table names each pointer's symbol (LC_DYSYMTAB), the symbol table its name (LC_SYMTAB), both in the
__LINKEDIT segment as the loader mapped it. Each pointer whose symbol is one of ours is written with ours, its
page writable for the write (`mach_vm_protect`, a copy made where the loader left it read-only).
"""
import ctypes
import mmap
import os
import struct

#: A 64-bit Mach-O's magic and its header's bytes; the load commands read, and a segment's and a section's bytes.
MAGIC, HEADER = 0xFEEDFACF, 32
SEGMENT, SYMTAB, DYSYMTAB, SEGMENT_BYTES, SECTION_BYTES = 0x19, 0x2, 0xB, 72, 80
#: A section's kinds that hold symbol pointers (non-lazy, lazy), in its flags' low byte.
POINTERS, KIND = (0x6, 0x7), 0xFF
#: An indirect symbol that names none: a local's or an absolute's pointer.
UNNAMED = 0x80000000 | 0x40000000
#: Where a dysymtab command holds its indirect symbols' offset, and a symbol's and a pointer's bytes.
INDIRECT_AT, NLIST, POINTER = 56, 16, 8
#: Mach's page protections: read, write, and a copy made of a page shared read-only.
READ, WRITE, COPY = 1, 2, 0x10
#: The image sought, by its file's name's head.
IMAGE = 'libmujoco'


def _read(layout, at):
    """The values `layout` (struct's) lays at the address `at`."""
    return struct.unpack_from(layout, ctypes.string_at(at, struct.calcsize(layout)))


def _image(libc, folder):
    """(header, slide) of the loaded image whose file lies in `folder` and is named IMAGE..."""
    libc._dyld_get_image_name.restype, libc._dyld_get_image_name.argtypes = ctypes.c_char_p, [ctypes.c_uint32]
    libc._dyld_get_image_header.restype, libc._dyld_get_image_header.argtypes = ctypes.c_void_p, [ctypes.c_uint32]
    libc._dyld_get_image_vmaddr_slide.restype = ctypes.c_ssize_t
    libc._dyld_get_image_vmaddr_slide.argtypes = [ctypes.c_uint32]
    folder = os.path.realpath(folder)
    for index in range(libc._dyld_image_count()):
        path = os.path.realpath((libc._dyld_get_image_name(index) or b'').decode('utf-8', 'replace'))
        if os.path.basename(path).startswith(IMAGE) and os.path.dirname(path) == folder:
            return libc._dyld_get_image_header(index), libc._dyld_get_image_vmaddr_slide(index)
    raise RuntimeError('no %s of %s is loaded' % (IMAGE, folder))


def _segment_read(at, sections, linkedit):
    """A segment's pointers' sections, and where the link edit lies where this is that one."""
    name, address, _vmsize, offset, _filesize, _most, _first, count, _flags = _read('<16sQQQQiiII', at + 8)
    if name.rstrip(b'\0') == b'__LINKEDIT':
        linkedit = (address, offset)
    for k in range(count):
        section = _read('<16s16sQQIIIIIIII', at + SEGMENT_BYTES + SECTION_BYTES * k)
        if section[8] & KIND in POINTERS:
            sections.append((section[2], section[3], section[9]))
    return linkedit


def _laid(header):
    """([(a pointer section's address, bytes, first indirect symbol)], __LINKEDIT's (address, file offset), the
    symbols' and the strings' file offsets, the indirect symbols') of the image at `header`."""
    magic, _cpu, _sub, _kind, commands, _size, _flags, _pad = _read('<IiiIIIII', header)
    if magic != MAGIC:
        raise RuntimeError('the image at %#x is no 64-bit Mach-O' % header)
    at, sections, linkedit, symbols, strings, indirect = header + HEADER, [], None, 0, 0, 0
    for _ in range(commands):
        command, size = _read('<II', at)
        if command == SEGMENT:
            linkedit = _segment_read(at, sections, linkedit)
        elif command == SYMTAB:
            symbols, _count, strings, _strsize = _read('<IIII', at + 8)
        elif command == DYSYMTAB:
            indirect = _read('<I', at + INDIRECT_AT)[0]
        at += size
    if linkedit is None or not symbols or not indirect:
        raise RuntimeError('the image at %#x names no symbols' % header)
    return sections, linkedit, symbols, strings, indirect


def _poke(libc, address, value):
    """`value` written at `address`, its page made writable for it - a copy where it was shared read-only."""
    libc.mach_vm_protect.restype = ctypes.c_int
    libc.mach_vm_protect.argtypes = [ctypes.c_uint, ctypes.c_uint64, ctypes.c_uint64, ctypes.c_int, ctypes.c_int]
    task = ctypes.c_uint.in_dll(libc, 'mach_task_self_').value
    page = address & ~(mmap.PAGESIZE - 1)
    refused = libc.mach_vm_protect(task, page, mmap.PAGESIZE, 0, READ | WRITE | COPY)
    if refused:
        raise OSError('mach_vm_protect refused %#x: %d' % (page, refused))
    ctypes.c_uint64.from_address(address).value = value


def bound(folder, ours):
    """[names] of `ours` ({name: address}) whose pointers in the IMAGE loaded from `folder` now hold ours."""
    libc = ctypes.CDLL(None)
    header, slide = _image(libc, folder)
    sections, (address, offset), symbols, strings, indirect = _laid(header)
    base, names = slide + address - offset, []
    for at, size, first in sections:
        for k in range(size // POINTER):
            symbol = _read('<I', base + indirect + 4 * (first + k))[0]
            if symbol & UNNAMED:
                continue
            name = ctypes.string_at(base + strings + _read('<I', base + symbols + NLIST * symbol)[0]).decode()
            if name[:1] == '_' and name[1:] in ours:
                _poke(libc, slide + at + POINTER * k, ours[name[1:]])
                names.append(name[1:])
    return names
