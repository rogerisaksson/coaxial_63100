"""The bootloader's states walked whole, the C and its stand-in: every op in every state."""
import struct
import zlib

import boot_node_kit as core
from coaxial.errors import RigError
from coaxial.simulated.boot import SimulatedBoot
from walked_kit import Replayed, twinned, walked

#: Two images of one size, five chunks each: small enough to walk every order.
SIZE = core.HEADER_OFFSET + 3 * 32
IMAGES = {'one': core.image(SIZE), 'other': core.image(SIZE, version=8)}
RECORD = bytes(range(40))
#: A byte of the image RAM loses by itself, what tells its loss, and a byte none has landed in.
LOST_AT, FLIPPED, ERASED = 700, 0xFF, b'\xff'
#: The bootloader's own state op (h_boot_state), and the names its stand-in says the same by.
SAID, TOLD = '>BBBBIIB12sIIBB', ('unit', 'position', 'held', 'of', 'valid', 'image', 'flags', 'boot')
#: What is told a node, in no order: a master's words, and RAM that loses a byte.
ORDERS = ('hold', 'assign', 'one', 'other', 'chunks but one', 'chunks', 'verify', 'record', 'seal', 'seal and keep', 'go',
          'a byte of RAM goes')


class Node(Replayed):

    """A node and what its master told it: its session held, the image offered, the record told since, its RAM hurt."""

    WORDS = {word: (lambda word: lambda node: node.heard(word))(word) for word in ORDERS}
    STANDS = (
        ('goes, and is not sealed', lambda s: not s['go'] or s['state'] == core.SEALED),
        ('is sealed over another image than the one offered', lambda s: s['state'] != core.SEALED or s['whole'] or s['hurt']),
        ('is sealed, and the record told is not in its flash', lambda s: s['state'] != core.SEALED or s['recorded']),
    )
    AFTER = {
        'verify': (
            ('answers verify other than it stands', lambda _was, now, _no: now['_yes'] == (now['state'] >= core.VERIFIED)),
            ('is taken back by a question it answers yes', lambda was, now, _no: not now['_yes'] or now['state'] >= was['state']),
        ),
        **{seal: (('answers seal other than it stood', lambda was, _now, no: (no is None) == (was['state'] >= core.VERIFIED)),)
           for seal in ('seal', 'seal and keep')},
    }

    def fresh(self):
        self.offered, self.told = None, b''
        self.hurt = self.yes = self.named = self.stays = False

    def heard(self, word):
        """`word` told: what refused it, None where taken. An erase and a record before a unit are nobody's."""
        self.named, self.stays = self.named or word == 'assign', self.stays or word == 'hold'
        if word in IMAGES and self.named:
            self.offered, self.told = word, b''
        elif word == 'record' and self.named:
            self.told = RECORD
        lost = word == 'a byte of RAM goes'
        if lost and (self.offered is None or self.read(core.RUN_BASE + LOST_AT, 1) == ERASED):
            return None                     # nothing has landed there to lose
        self.hurt = self.hurt or lost
        return self.said(word, IMAGES[self.offered or 'one'])

    def said(self, word, image):
        """`word` said to the node itself, `image` the one its master streams."""
        raise NotImplementedError

    def read(self, at, n):
        raise NotImplementedError

    def flags(self, state, go, *memories):
        """The node's flags, its `memories` by their sums."""
        image = IMAGES.get(self.offered or '')
        return {'state': state, 'go': bool(go), 'stays': self.stays, 'hurt': self.hurt, 'told': bool(self.told), 'offered': self.offered,
                'whole': image is not None and self.read(core.RUN_BASE, SIZE) == image,
                'recorded': self.read(core.RECORD_BASE, len(self.told)) == self.told,
                **{'memory %d' % k: zlib.crc32(m) for k, m in enumerate(memories)}, '_yes': self.yes}


class NodeC(Node):

    """boot_core.c in its harness (`boot_node_kit`)."""

    def __init__(self, lib):
        self.lib = lib
        super().__init__()

    def fresh(self):
        super().fresh()
        self.node = core.Node(self.lib)

    def read(self, at, n):
        return self.node.read(at, n)

    def said(self, word, image):
        node, session = self.node, struct.pack('>I', core.SESSION)
        asks = {'hold': (core.HOLD, session), 'assign': (core.ASSIGN, core.UID + bytes([2, 2, 0])), 'go': (core.GO, session)}
        takes = {'record': (core.RECORD, struct.pack('>H', 0) + RECORD), 'seal': (core.SEAL, b''),
                 'seal and keep': (core.SEAL, bytes([core.PERSIST]))}
        if word in asks:
            node.op(*asks[word])
        elif word in takes:
            took, why = node.took(*takes[word])
            return None if took else why
        elif word in IMAGES:
            node.op(core.ERASE, core.erase_request(IMAGES[word]))
        elif word.startswith('chunks'):
            core.stream(node, image, skip=(1,) if word == 'chunks but one' else ())
        elif word == 'verify':
            self.yes = bool(node.op(core.VERIFY)[0])
        else:
            node.write(core.RUN_BASE + LOST_AT, bytes([node.read(core.RUN_BASE + LOST_AT, 1)[0] ^ FLIPPED]))
        return None

    def state(self):
        node = self.node
        return self.flags(node.state, node.go, node.op(core.STATE), node.op(core.MISSING), node.read(core.RUN_BASE, SIZE),
                          node.read(core.RECORD_BASE, 64), node.read(core.STORE_BASE, 16))


class NodeStandIn(Node):

    """The stand-in's bootloader, told what the C is."""

    def fresh(self):
        super().fresh()
        self.node = SimulatedBoot(uid=core.UID, type_=core.TYPE)

    def read(self, at, n):
        part, base = (self.node.ram, core.RUN_BASE) if at >= core.RUN_BASE else (self.node.record_sector, core.RECORD_BASE)
        return bytes(part[at - base:at - base + n])

    def said(self, word, image):
        node = self.node
        try:
            if word == 'hold':
                node.hold(core.SESSION)
            elif word == 'assign':
                node.assign(core.UID.hex(), 2, 2)
            elif word in IMAGES:
                node.erase(core.TYPE, IMAGES[word])
            elif word.startswith('chunks'):
                for i, piece in [(i, piece) for i, piece in enumerate(core.chunks_of(image)) if word == 'chunks' or i != 1]:
                    node.chunk(i, piece)
            elif word == 'verify':
                self.yes = node.verify()[0]
            elif word == 'record':
                node.record(0, RECORD)
            elif word.startswith('seal'):
                node.seal(word == 'seal and keep')
            elif word == 'go':
                node.go(core.SESSION)
            else:
                node.ram[LOST_AT] ^= FLIPPED
        except RigError as why:
            return str(why)
        return None

    def state(self):
        node, told = self.node, self.node.state()
        return {**self.flags(node._state, node.jumped), **{k: told[k] for k in TOLD}}


class NodeAlike(NodeC):

    """The C's node by the flags its stand-in tells too."""

    def state(self):
        _state, _type, *told = struct.unpack(SAID, self.node.op(core.STATE))
        unit, position, held, of, valid, _uid, size, crc, flags, boot = told
        return {**self.flags(self.node.state, self.node.go),
                **dict(zip(TOLD, (unit, position, held, of, bool(valid), (size, crc), flags, boot)))}


def test_every_op_from_every_state(report, node):
    """A node is what its state says, whatever it is told and in whatever order: sealed only over the image offered and the
    record told, gone only while sealed, and no question it answers yes takes it back."""
    walk = walked(NodeC(node.lib))
    report.check('every op from every state a node comes to: it is what its state says', walk.right, walk.said())


def test_the_stand_in_is_the_bootloader(report, node):
    """The stand-in's bootloader told every op in every state the C comes to: a flag kept beside its state had it sealed over a
    record not in its flash, and gone with no seal."""
    walk = twinned(NodeAlike(node.lib), NodeStandIn())
    report.check('the stand-in\'s bootloader (the other) stands as the C (the one) in every state', walk.right, walk.said())


TESTS = (test_every_op_from_every_state, test_the_stand_in_is_the_bootloader)
