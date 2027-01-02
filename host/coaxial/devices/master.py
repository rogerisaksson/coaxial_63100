"""The master on a segment of nodes in their bootloaders: enumerate, assign, stream, seal, go."""
import zlib
from abc import ABC, abstractmethod
from typing import Any

from coaxial import errors
from coaxial.devices.boot import BLANK_UNIT, CHUNK, MISSING_ROUNDS, UID_BYTES, chunks_of


class Segment(ABC):
    """One serial segment as the master sees it: the blank nodes at unit 247
    as one voice, and any node by its unit.
    """

    @abstractmethod
    def blank(self) -> Any:
        """A BootControl addressed to unit 247 - every blank node hears it, and
        only the node a prefix names answers.
        """

    @abstractmethod
    def at(self, unit) -> Any:
        """A BootControl addressed to one unit."""


class TransportSegment(Segment):
    """A segment over one transport: a Board per unit, built on demand."""

    def __init__(self, transport):
        self._transport = transport
        self._boards = {}

    def _boot(self, unit):
        if unit not in self._boards:
            from coaxial.devices.board import Board
            self._boards[unit] = Board(self._transport, unit=unit)
        return self._boards[unit].boot

    def blank(self):
        return self._boot(BLANK_UNIT)

    def at(self, unit):
        return self._boot(unit)


def enumerate_blank(blank):
    """Every blank node on a segment, by the prefix search on the unique id:
    `who` with no prefix first; two nodes answering at once is a CRC
    error or a frame error on the wire, and either splits the prefix one
    bit deeper, 96 at most.
    """
    found, todo = [], [(0, 0)]
    while todo:
        bits, prefix = todo.pop()
        head = (prefix << (UID_BYTES * 8 - bits)).to_bytes(UID_BYTES, 'big')[:(bits + 7) // 8]
        try:
            node = blank.who(bits, head)
        except (errors.CrcError, errors.FrameError):
            if bits < UID_BYTES * 8:
                todo += [(bits + 1, prefix << 1), (bits + 1, prefix << 1 | 1)]
            continue
        if node is not None:
            found.append(node)
    return sorted(found, key=lambda n: n['uid'])


class Master:
    """The master on one segment (docs/BOOT.md): hold, enumerate, assign off
    the table, one erase and one stream per type, then each node's
    missing, verify, record and seal, then go.
    """

    def __init__(self, segment, table, images, records, session=1, persist=False):
        self.segment = segment
        self.table = table
        self.images = images
        self.records = records
        self.session = session
        self.persist = persist
        self.unknown = []

    def run(self, nodes=None):
        """Every node through to go - `nodes` those a search already found (`enumerate_blank`), searched for
        here where none are given; returns {unit: its state sealed, read before the jump}: a node gone to
        its application answers no bootloader's rate."""
        blank = self.segment.blank()
        blank.hold(self.session)
        nodes = enumerate_blank(blank) if nodes is None else nodes
        assigned = {}
        for node in nodes:
            row = self.table.get(node['uid'])
            if row is None:
                self.unknown.append(node['uid'])
                continue
            blank.assign(node['uid'], row['unit'], row['position'], row.get('terminate', False))
            assigned[row['unit']] = row['type']
        for type_ in sorted(set(assigned.values())):
            image = self.images[type_]
            blank.erase(type_, image)
            for index, piece in enumerate(chunks_of(image)):
                blank.chunk(index, piece)
        states = {}
        for unit, type_ in sorted(assigned.items()):
            node = self.segment.at(unit)
            image = self.images[type_]
            chunks = chunks_of(image)
            for _round in range(MISSING_ROUNDS):
                left = node.missing()
                if not left:
                    break
                for index in left:
                    node.chunk(index, chunks[index])
            ok, crc = node.verify()
            if not ok:
                raise errors.DeviceStateError(
                    'unit %d did not verify: it summed %08x against %08x'
                    % (unit, crc, zlib.crc32(image)))
            record = self.records.get(unit, b'')
            for at in range(0, len(record), CHUNK):
                node.record(at, record[at:at + CHUNK])
            node.seal(self.persist)
            states[unit] = node.state()
        blank.go(self.session)
        return states
