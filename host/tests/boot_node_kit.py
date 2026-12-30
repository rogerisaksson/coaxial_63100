"""One blank node in the bootloader's C harness, spoken to op by op, and the master's sequence on it."""
import ctypes
import os
import struct
import zlib

from tools.cores.build import cached, find_cc

from test_modbus_core import Report

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
BOOT = os.path.join(REPO, 'boot')
SOURCES = [os.path.join(BOOT, 'test', 'harness.c'),
           os.path.join(BOOT, 'src', 'boot_core.c'),
           os.path.join(BOOT, 'src', 'boot_image.c'),
           os.path.join(REPO, 'comms', 'src', 'wire.c')]
INCLUDES = [os.path.join(BOOT, 'inc'), os.path.join(REPO, 'comms', 'inc')]

#: The layout the harness builds, docs/BOOT.md's map: the image runs from
#: D2 SRAM, flash keeps a sealed copy and the record.
RUN_BASE, RUN_BYTES = 0x30000000, 288 * 1024
STORE_BASE = 0x08020000
RECORD_BASE = 0x081E0000
SEAL_MAGIC, PERSIST = 0x4C414553, 1
CHUNK, WORD = 224, 32
HEADER_OFFSET, MAGIC = 0x400, 0x50415843
UNIT_BLANK = 247
#: The ops, boot.h's numbers.
HOLD, WHO, ASSIGN, ERASE, CHUNK_OP, MISSING, VERIFY, RECORD, SEAL, GO, STATE, DUMP, STAY = range(13)
BLANK, HELD, ASSIGNED, ERASED, VERIFIED, SEALED = range(6)
TYPE = 1
#: The bootloader's own version, boot.h's BOOT_VERSION: the last byte of its state.
VERSION = 3
#: boot_hand_t, and its two magics.
HAND, HAND_MAGIC, STAY_MAGIC = '<IIBBBxII', 0x444E4148, 0x59415453
UID = bytes(range(0x10, 0x1C))
SESSION = 0x5EED0001


def image(size, type_=TYPE, version=7):
    """An application image: a stack pointer in DTCM, a thumb reset
    vector inside the application, the header, then a pattern."""
    body = bytearray((i * 7 + 3) & 0xFF for i in range(size))
    struct.pack_into('<II', body, 0, 0x20010000, RUN_BASE + 0x1001)
    struct.pack_into('<IIII', body, HEADER_OFFSET, MAGIC, size, version, type_)
    return bytes(body)


class Node:
    """One blank node in the harness, spoken to op by op."""

    def __init__(self, lib, type_=TYPE, uid=UID):
        self.lib = lib
        lib.boot_h_said.restype = ctypes.c_char_p
        lib.boot_h_reset(type_, uid)

    def op(self, op, payload=b''):
        """The reply's payload, b'' for silence, None for a reply that
        overflowed."""
        out = ctypes.create_string_buffer(253)
        n = self.lib.boot_h_op(op, payload, len(payload), out, 253)
        return None if n < 0 else out.raw[:n]

    def took(self, op, payload=b''):
        got = self.op(op, payload)
        if got is None:
            return False, 'no reply'
        return (got[0] == 1, got[2:2 + got[1]].decode() if got[0] == 0 else '')

    def read(self, address, n):
        out = ctypes.create_string_buffer(n)
        self.lib.boot_h_read(address, out, n)
        return out.raw

    def write(self, address, data):
        self.lib.boot_h_write(address, data, len(data))

    def reboot(self):
        """A reset: the state gone, flash and RAM kept."""
        self.lib.boot_h_reboot()

    def power_cycle(self):
        """The state gone, RAM noise, flash kept."""
        self.lib.boot_h_power_cycle()

    def ready(self, bytes_=0, crc=0):
        """The reset's gate, with what the slot names."""
        return bool(self.lib.boot_h_ready(bytes_, crc))

    def hand(self, slot=None):
        """The slot the jump leaves, from the one it found (noise by default): (magic, stay,
        unit, position, flags, bytes, crc)."""
        found = ctypes.create_string_buffer(
            bytes((i * 37 + 11) & 0xFF for i in range(32)) if slot is None
            else struct.pack(HAND, *slot).ljust(32, b'\0'), 32)
        self.lib.boot_h_hand(found)
        return struct.unpack(HAND, found.raw[:struct.calcsize(HAND)])

    state = property(lambda self: self.lib.boot_h_state())
    unit = property(lambda self: self.lib.boot_h_unit())
    go = property(lambda self: bool(self.lib.boot_h_go()))
    valid = property(lambda self: bool(self.lib.boot_h_app_valid()))
    said = property(lambda self: self.lib.boot_h_said().decode())
    programs = property(lambda self: self.lib.boot_h_programs())
    writes = property(lambda self: self.lib.boot_h_writes())
    erases = property(lambda self: self.lib.boot_h_erases())


def chunks_of(img):
    return [img[i:i + CHUNK] for i in range(0, len(img), CHUNK)]


def erase_request(img):
    return struct.pack('>BIIH', TYPE, len(img), zlib.crc32(img), len(chunks_of(img)))


def stream(node, img, skip=()):
    for i, piece in enumerate(chunks_of(img)):
        if i not in skip:
            node.op(CHUNK_OP, struct.pack('>H', i) + piece)


def missing(node):
    got = node.op(MISSING)
    first, count = struct.unpack('>HH', got[:4])
    bitmap = got[4:]
    return [i for i in range(first, count) if not bitmap[i // 8] & (1 << (i % 8))]


def session(node, img, record=b''):
    """The master's sequence on one node, up to the seal."""
    node.op(HOLD, struct.pack('>I', SESSION))
    node.op(ASSIGN, UID + bytes([2, 2, 0]))
    node.op(ERASE, erase_request(img))
    stream(node, img)
    ok, crc = struct.unpack('>BI', node.op(VERIFY))
    for at in range(0, len(record), CHUNK):
        node.took(RECORD, struct.pack('>H', at) + record[at:at + CHUNK])
    return ok, crc


def sealed(node, img, flags=b''):
    """An image through seal on a fresh session; the took pair."""
    session(node, img)
    return node.took(SEAL, flags)


def run(roster, name='bootcore'):
    """The roster on the core built for this host as `name`: test_boot_client.py's too, on its
    own - two suites at once do not share a library file."""
    cc = find_cc()
    if cc is None:
        print('  SKIP  no host C compiler; setup.ps1 installs one')
        print('\n0 passed, 0 failed')
        return 0
    lib_path, warnings = cached(SOURCES, INCLUDES, name)
    lib = ctypes.CDLL(lib_path)
    lib.boot_h_crc32.restype = ctypes.c_uint32
    lib.boot_h_programs.restype = ctypes.c_uint32
    lib.boot_h_erases.restype = ctypes.c_uint32
    lib.boot_h_writes.restype = ctypes.c_uint32
    lib.boot_h_ready.argtypes = [ctypes.c_uint32, ctypes.c_uint32]
    report = Report()
    report.check('boot/ builds warning-free with the firmware flags',
                 not warnings, '; '.join(warnings[:3]))
    for test in roster:
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report, Node(lib))
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0
