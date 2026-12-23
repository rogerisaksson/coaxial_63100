"""The test ops an image holds, off its ELF: each handler's symbol and its row of the length table."""
import struct
from pathlib import Path

from coaxial.comm import protocol

#: The ops a test build alone compiles (CMD_TEST_OPS, CMakeLists.txt's Debug): (the handler's symbol, (device, op)).
#: A static handler keeps its symbol at -Og, which inlines no function called once; the row is the image's data.
TEST_OPS = (('h_gate_drivers_stall', (protocol.DEVICE_GATE_DRIVERS, int(protocol.GateOp.STALL))),)
#: cmd_length.c's fixed shapes behind 0x6E, by the name GCC gives a function's static (`k_dev_shapes.0`), and one
#: of its rows: device, op, the bytes that settle it, its length (dev_shape_t, four u8).
SHAPES, ROW = 'k_dev_shapes', struct.Struct('<4B')
#: A 32-bit little-endian ELF's ident, its section header's fields (Elf32_Shdr) and a symbol's (Elf32_Sym).
IDENT, SECTION, SYMBOL = b'\x7fELF\x01\x01', struct.Struct('<10I'), struct.Struct('<3I2BH')
#: Where the header keeps the section table's offset, then its entry size, count and names' index.
SHOFF_AT, SHENT_AT = 0x20, 0x2E
SHT_SYMTAB = 2


def _sections(data):
    """[(type, addr, offset, size, link)] of each section of the ELF `data`."""
    if data[:len(IDENT)] != IDENT:
        raise ValueError('not a 32-bit little-endian ELF')
    offset = struct.unpack_from('<I', data, SHOFF_AT)[0]
    size, count = struct.unpack_from('<2H', data, SHENT_AT)
    rows = (SECTION.unpack_from(data, offset + k * size) for k in range(count))
    return [(kind, addr, at, length, link) for _name, kind, _flags, addr, at, length, link, *_rest in rows]


def symbols(data):
    """{name: (value, size, section)} of the ELF `data`'s symbol table."""
    sections = _sections(data)
    out = {}
    for kind, _addr, at, length, link in sections:
        if kind != SHT_SYMTAB:
            continue
        names = sections[link]
        for k in range(length // SYMBOL.size):
            name, value, size, _info, _other, section = SYMBOL.unpack_from(data, at + k * SYMBOL.size)
            end = data.index(b'\0', names[2] + name)
            out[data[names[2] + name:end].decode('ascii', 'replace')] = (value, size, section)
    return out


def rows(data, found=None):
    """(device, op) of every row of the length table the ELF `data` holds, none where it holds no table."""
    found = symbols(data) if found is None else found
    table = next((held for name, held in found.items() if name.split('.')[0] == SHAPES), None)
    if table is None:
        return ()
    value, size, section = table
    _kind, addr, at, _length, _link = _sections(data)[section]
    start = at + value - addr
    return tuple((device, op) for device, op, _have, _len in ROW.iter_unpack(data[start:start + size]))


def held(elf):
    """{handler: (whether the image holds its symbol, whether its op's row)} of each test op, for the ELF at `elf`."""
    data = Path(elf).read_bytes()
    found = symbols(data)
    laid = rows(data, found)
    return {handler: (handler in found, op in laid) for handler, op in TEST_OPS}
