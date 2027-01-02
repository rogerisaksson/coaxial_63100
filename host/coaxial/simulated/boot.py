"""A blank node in its bootloader: boot_core.c's rules over bytearray RAM and store (docs/BOOT.md).
"""
import struct
import zlib

from coaxial.devices.boot import (BLANK_UNIT, BOOTLOADER, CHUNK, HEADER, MAGIC, RECORD_MAX, RUN_BASE,
                                  RUN_BYTES, SEAL_MAGIC, STATES, WORD, BootControl)
from coaxial.devices.master import Segment
from coaxial.errors import CrcError, DeviceStateError, NoReplyError

#: The stand-in's unique id, twelve bytes as the part's.
UID = bytes(range(0x10, 0x1C))
TYPE = 1
#: Where a node is, boot_core.c's boot_state_t in order: the one value of it (`STATES` their names).
BLANK, HELD, ASSIGNED, ERASED, VERIFIED, SEALED = range(len(STATES))


def _refused(words):
    raise DeviceStateError(words)


class SimulatedBoot(BootControl):
    """One blank node: the state machine over bytearray RAM, where the image
    runs, and a store - the seal word first, the image behind it."""

    def __init__(self, type_=TYPE, uid=UID):
        self.type = type_
        self.uid = uid
        self.ram = bytearray(b'\xff' * RUN_BYTES)
        self.store = bytearray(b'\xff' * (WORD + RUN_BYTES))
        self.record_sector = bytearray(b'\xff' * RECORD_MAX)
        self.stores = 0                   # how often the store was written
        self.reboot()

    def reboot(self):
        """A reset: the state gone, RAM and flash kept."""
        self._enter(BLANK)
        self.unit = BLANK_UNIT
        self.position = 0
        self.flags = 0
        self.session = 0
        self.offered = (0, 0)             # the size and the sum of the image offered
        self.held = set()
        self.first = b''                  # the first word, held back; empty where none is
        self.record_bytes = bytearray()
        self.image = (0, 0)               # what RAM holds verified

    def _enter(self, state):
        """The one way into a state, as boot_core.c's `enter`: a go given in the one before goes with it."""
        self._state, self.jumped = state, False

    @property
    def size(self):
        """The size of the image offered."""
        return self.offered[0]

    @property
    def chunks(self):
        """How many chunks the image offered comes in."""
        return -(-self.size // CHUNK)

    @property
    def verified(self):
        """Whether the image offered is the one held: the state's to say, kept nowhere else."""
        return self._state >= VERIFIED

    # -- what the node holds ---------------------------------------------

    def valid(self, memory=None):
        memory = self.ram if memory is None else memory
        sp, reset = struct.unpack_from('<II', memory, 0)
        magic, size, _v, type_ = struct.unpack_from('<IIII', memory, HEADER)
        return (0x20000000 < sp <= 0x20020000 and reset & 1
                and RUN_BASE < reset < RUN_BASE + RUN_BYTES
                and magic == MAGIC and type_ == self.type
                and HEADER < size <= RUN_BYTES)

    def _image_crc(self):
        head = self.first or self.ram[:WORD]
        return zlib.crc32(bytes(head) + bytes(self.ram[WORD:self.size]))

    def stored(self):
        """(size, crc) the store's seal names over a whole copy, or None."""
        magic, size, crc, type_ = struct.unpack_from('<IIII', self.store, 0)
        copy = memoryview(self.store)[WORD:WORD + size]
        if (magic != SEAL_MAGIC or type_ != self.type or not HEADER < size <= RUN_BYTES
                or not self.valid(copy) or zlib.crc32(copy) != crc):
            return None
        return size, crc

    # -- the ops -----------------------------------------------------------

    def state(self):
        return {'state': STATES[self._state], 'type': self.type, 'unit': self.unit,
                'position': self.position, 'held': len(self.held), 'of': self.chunks,
                'valid': bool(self.valid()), 'uid': self.uid.hex(),
                'image': self.image, 'flags': self.flags, 'boot': BOOTLOADER}

    def stay(self):
        _refused('this node is in its bootloader already')

    def hold(self, session):
        if self._state == BLANK:
            self._enter(HELD)
        self.session = session

    #: The bits of a part's unique id.
    UID_BITS = 96

    def who(self, bits=0, prefix=b''):
        if not 0 <= bits <= self.UID_BITS:
            return None
        mine = int.from_bytes(self.uid, 'big') >> (self.UID_BITS - bits) if bits else 0
        theirs = int.from_bytes(bytes(prefix).ljust(12, b'\0'), 'big') >> (self.UID_BITS - bits) if bits else 0
        if mine != theirs:
            return None
        return {'uid': self.uid.hex(), 'type': self.type,
                'state': STATES[self._state], 'unit': self.unit}

    def assign(self, uid, unit, position, terminate=False):
        if bytes.fromhex(uid) != self.uid:
            return None
        if unit == 0 or unit >= BLANK_UNIT:
            _refused('a unit is 1..246 - 0 is broadcast and 247 is every blank node')
        self.unit, self.position = unit, position
        self.flags = 1 if terminate else 0
        self._enter(ASSIGNED)

    def erase(self, type_, image):
        self.offer(type_, len(image), zlib.crc32(image))

    def offer(self, type_, size, crc):
        if type_ != self.type or self._state < ASSIGNED or not WORD <= size <= RUN_BYTES:
            return
        self.offered = size, crc
        self.first, self.record_bytes = b'', bytearray()
        held_size = struct.unpack_from('<I', self.ram, HEADER + 4)[0]
        kept = self.valid() and (held_size, self._image_crc()) == self.offered
        if not kept and self.stored() == self.offered:
            self.ram[:self.size] = self.store[WORD:WORD + self.size]
            kept = True                                 # copied: nothing streams
        if kept:
            self.held = set(range(self.chunks))
            self._enter(VERIFIED)
            return
        self.ram[:self.size] = b'\xff' * self.size
        self.held = set()
        self._enter(ERASED)

    def chunk(self, index, data):
        if self._state not in (ERASED, VERIFIED) or not 0 <= index < self.chunks or index in self.held:
            return
        at = index * CHUNK
        if not data or not min(CHUNK, self.size - at) <= len(data) <= CHUNK:
            return                                  # a short one is dropped, as a long one is
        data = data[:max(0, self.size - at)]
        if not data:
            return
        if at == 0:
            self.first = bytes(data[:WORD]).ljust(WORD, b'\xff')
            self.ram[WORD:at + len(data)] = data[WORD:]
        else:
            self.ram[at:at + len(data)] = data
        self.held.add(index)

    def missing(self):
        return [i for i in range(self.chunks) if i not in self.held]

    def verify(self):
        if self._state < ERASED or len(self.held) != self.chunks:
            return False, 0
        crc = self._image_crc()
        # The state follows the answer where the two disagree: a no takes back a seal too, a yes nothing.
        whole = crc == self.offered[1]
        if whole != self.verified:
            self._enter(VERIFIED if whole else ERASED)
        return self.verified, crc

    def record(self, offset, data):
        if self._state < ASSIGNED:
            _refused('a record goes to an assigned node - assign first')
        if offset < 0 or offset + len(data) > RECORD_MAX:
            _refused('the record is at most 2048 bytes')
        if offset > len(self.record_bytes):
            self.record_bytes.extend(b'\xff' * (offset - len(self.record_bytes)))
        self.record_bytes[offset:offset + len(data)] = data
        if self._state == SEALED:
            self._enter(VERIFIED)           # a record told after the seal is owed one more

    def _record_kept(self):
        """The record in its sector, padded to whole words, the sector erased only where it holds another."""
        padded = bytes(self.record_bytes).ljust(-(-len(self.record_bytes) // WORD) * WORD, b'\xff')
        if bytes(self.record_sector[:len(padded)]) != padded:
            self.record_sector[:] = b'\xff' * RECORD_MAX
            self.record_sector[:len(padded)] = padded

    def seal(self, persist=False):
        if not self.verified:
            _refused('the image is not verified - verify first, and it must say ok')
        if self.record_bytes:
            self._record_kept()
        if self.first:
            self.ram[:WORD] = self.first
            self.first = b''
        if persist and self.valid() and self.stored() != self.offered:
            self.store[:] = b'\xff' * len(self.store)
            self.store[WORD:WORD + self.size] = self.ram[:self.size]
            self.store[:16] = struct.pack('<IIII', SEAL_MAGIC, *self.offered, self.type)
            self.stores += 1
        self.image = self.offered
        self._enter(SEALED)

    def go(self, session):
        if session == self.session and self._state == SEALED and self.valid():
            self.jumped = True

    def dump(self, offset):
        return offset, bytes(self.record_sector[offset:offset + CHUNK])


class SimulatedSegment(Segment):
    """A bus of blank nodes."""

    def __init__(self, nodes):
        self.nodes = list(nodes)

    def blank(self):
        return _Blank(self.nodes)

    def at(self, unit):
        for node in self.nodes:
            if node.unit == unit:
                return node
        raise DeviceStateError('no node answers to unit %d on this segment' % unit)


class _Blank(BootControl):
    """Unit 247's voice: the broadcasts reach every node, `who` and `assign`
    the nodes the prefix or the uid names, and the rest whichever nodes
    are still blank - one answers, two collide.
    """

    def __init__(self, nodes):
        self.nodes = nodes

    def _one(self, answers):
        answers = [a for a in answers if a is not None]
        if len(answers) > 1:
            raise CrcError('%d nodes answered at once' % len(answers))
        return answers[0] if answers else None

    def _blank(self):
        """The one blank node; silence, as the wire says it, when none is."""
        node = self._one([n for n in self.nodes if n.unit == BLANK_UNIT])
        if node is None:
            raise NoReplyError('no node answers at unit %d' % BLANK_UNIT)
        return node

    def state(self):
        return self._blank().state()

    def stay(self):
        return self._blank().stay()

    def hold(self, session):
        for node in self.nodes:
            node.hold(session)

    def who(self, bits=0, prefix=b''):
        return self._one([n.who(bits, prefix) for n in self.nodes])

    def assign(self, uid, unit, position, terminate=False):
        for node in self.nodes:
            node.assign(uid, unit, position, terminate)

    def erase(self, type_, image):
        for node in self.nodes:
            node.erase(type_, image)

    def offer(self, type_, size, crc):
        for node in self.nodes:
            node.offer(type_, size, crc)

    def chunk(self, index, data):
        for node in self.nodes:
            node.chunk(index, data)

    def missing(self):
        return self._blank().missing()

    def verify(self):
        return self._blank().verify()

    def record(self, offset, data):
        return self._blank().record(offset, data)

    def seal(self, persist=False):
        return self._blank().seal(persist)

    def go(self, session):
        for node in self.nodes:
            node.go(session)

    def dump(self, offset):
        return self._blank().dump(offset)
