"""A loaded library's own memory, kept and put back: a C core's every static, for a walk.

    image = Image(lib)                 # `lib` a ctypes.CDLL of its own copy; Unmapped where this host cannot say
    kept = image.save()                # what differs from the memory it was made on
    image.load(kept)                   # the library as it stood then
    image.moved(kept)                  # {static: how many of its bytes differ now}, by the library's own symbols

A C core with no heap is its statics (MISRA C Dir 4.12), so its state is its writable sections: Windows' are read off
the loaded image's own header, Linux' off the library's program headers. A page at a time, only those that moved are kept.
"""
import bisect
import collections
import ctypes
import os
import re
import shutil
import struct
import subprocess
import sys

from machine.libm_bound import MAPS
from tools.cores.compiler import find_cc

#: A page, bytes: the grain a state is kept by.
PAGE = 4096
#: A PE image's sections a core's statics lie in, and what tells a section written to.
SECTIONS, WRITTEN = (b'.data', b'.bss', b'.buffers', b'.boot_ha'), 0x80000000
#: Where a PE header says where it begins, its sections' count and size, and a section's row.
PE_AT, COUNT_AT, OPTIONAL_AT, FIRST_AT, ROW = 0x3C, 6, 20, 24, 40
#: Where a PE64 header's optional part says the address its symbols are told by, and how much of a file holds it.
IMAGE_BASE_AT, HEADED = 24, 4096
#: An ELF64 file's header says where its program headers begin, their size and count; a header's fields, a segment loaded,
#: the range sealed read-only once relocated, a segment written to.
PHDRS_AT, PHDR_SIZE_AT, PHDR = 0x20, 0x36, '<IIQQQQQQ'
PT_LOAD, PT_RELRO, PF_W = 1, 0x6474E552, 2
#: A static as nm prints one: its address, its kind (data or bss, its own file's or the library's), its name.
STATIC = re.compile(r'^([0-9a-f]+) [bBdD] (\S+)$', re.M)


class Unmapped(RuntimeError):

    """This host's loader does not say where a library's memory lies."""


def _windows(lib):
    """(where `lib` lies against its symbols, [(address, bytes)] of its writable sections), off its image's header."""
    base = lib._handle
    with open(lib._name, 'rb') as f:
        head = f.read(HEADED)
    told = struct.unpack_from('<Q', head, struct.unpack_from('<I', head, PE_AT)[0] + FIRST_AT + IMAGE_BASE_AT)[0]
    pe = struct.unpack('<I', ctypes.string_at(base + PE_AT, 4))[0]
    count = struct.unpack('<H', ctypes.string_at(base + pe + COUNT_AT, 2))[0]
    first = pe + FIRST_AT + struct.unpack('<H', ctypes.string_at(base + pe + OPTIONAL_AT, 2))[0]
    runs = []
    for k in range(count):
        row = ctypes.string_at(base + first + ROW * k, ROW)
        size, at = struct.unpack('<II', row[8:16])
        if row[:8].rstrip(b'\0') in SECTIONS and struct.unpack('<I', row[36:40])[0] & WRITTEN:
            runs.append((base + at, size))
    return base - told, runs


def writable(head):
    """(the address an ELF64 file's first page loads at, [(address, bytes)] of its writable memory), by its header `head`
    and as its symbols tell addresses: each segment loaded writable, its .bss with it, less the pages the loader seals
    read-only once it has relocated them."""
    at, size, count = struct.unpack_from('<Q', head, PHDRS_AT)[0], *struct.unpack_from('<HH', head, PHDR_SIZE_AT)
    rows = [struct.unpack_from(PHDR, head, at + size * k) for k in range(count)]
    loads = [(vaddr, memsz, flags) for kind, flags, _offset, vaddr, _paddr, _filesz, memsz, _align in rows if kind == PT_LOAD]
    sealed = max((vaddr + memsz for kind, _flags, _offset, vaddr, _paddr, _filesz, memsz, _align in rows if kind == PT_RELRO),
                 default=0) // PAGE * PAGE
    runs = [(max(vaddr, sealed), vaddr + memsz - max(vaddr, sealed)) for vaddr, memsz, flags in loads
            if flags & PF_W and vaddr + memsz > max(vaddr, sealed)]
    return min((vaddr for vaddr, _memsz, _flags in loads), default=0) // PAGE * PAGE, runs


def _linux(lib):
    """(where `lib` lies against its symbols, [(address, bytes)] of its writable memory), off its file's program headers
    (`writable`). Read off the process's map instead, the unnamed map after the library's own was taken for its .bss:
    another's, gone by the time it was put back."""
    with open(lib._name, 'rb') as f:
        first, runs = writable(f.read(HEADED))
    with open(MAPS, encoding='utf-8') as maps:
        mapped = [int(line.split('-', 1)[0], 16) for line in maps if line.rstrip().endswith(os.path.realpath(lib._name))]
    if not mapped:
        return 0, []
    lies = min(mapped) - first
    return lies, [(lies + at, n) for at, n in runs]


def _statics(path):
    """[(address, name)] of the statics of the library at `path`, in order, as its compiler's nm tells them; none, no nm."""
    beside = os.path.join(os.path.dirname(find_cc() or ''), 'nm')
    nm = shutil.which(beside) or shutil.which('nm')
    if not nm:
        return []
    said = subprocess.run([nm, path], capture_output=True, text=True, check=False).stdout
    return sorted((int(at, 16), name) for at, name in STATIC.findall(said))


class Image:

    """The writable memory of `lib`, as it stood when this was made its base."""

    def __init__(self, lib):
        reads = {'win32': _windows, 'linux': _linux}.get(sys.platform)
        self._lies, self.runs = reads(lib) if reads else (0, [])
        if not self.runs:
            raise Unmapped('no map of a library\'s memory on %s' % sys.platform)
        self.bytes = sum(n for _at, n in self.runs)
        self._base = [ctypes.string_at(at, n) for at, n in self.runs]
        self._statics = _statics(lib._name)

    def _named(self, address):
        """The static that holds `address`."""
        k = bisect.bisect_right(self._statics, (address - self._lies, '\x7f')) - 1
        return self._statics[k][1] if k >= 0 else '?'

    def save(self):
        """{(run, offset): its page} of the pages that differ from the base."""
        kept = {}
        for k, ((at, n), base) in enumerate(zip(self.runs, self._base)):
            now = ctypes.string_at(at, n)
            if now != base:
                kept.update({(k, o): now[o:o + PAGE] for o in range(0, n, PAGE) if now[o:o + PAGE] != base[o:o + PAGE]})
        return kept

    def load(self, kept):
        """The memory as `save` kept it."""
        for (at, n), base in zip(self.runs, self._base):
            ctypes.memmove(at, base, n)
        for (k, o), page in kept.items():
            ctypes.memmove(self.runs[k][0] + o, page, len(page))

    def moved(self, kept):
        """{static: how many of its bytes are other than as `kept` has them}."""
        out, now = collections.Counter(), self.save()
        for k, o in now.keys() | kept.keys():
            base = self._base[k][o:o + PAGE]
            was, new = kept.get((k, o), base), now.get((k, o), base)
            if was != new:
                out.update(self._named(self.runs[k][0] + o + i) for i, (a, b) in enumerate(zip(was, new)) if a != b)
        return out
