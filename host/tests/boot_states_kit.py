"""The bootloader's states, walked whole: every op from every state a node can come to."""
import struct
import zlib
from collections import deque

import boot_node_kit as core

#: Two images of one size, five chunks each: small enough to walk every order.
SIZE = core.HEADER_OFFSET + 3 * 32
IMAGES = {'one': core.image(SIZE), 'other': core.image(SIZE, version=8)}
RECORDS = {'record': bytes(range(40))}
SESSION = struct.pack('>I', core.SESSION)


def _said(node, did, word):
    """One word of the walk told to the node; what it answered to a `verify` or a `seal`, else None."""
    if word == 'hold':
        node.op(core.HOLD, SESSION)
    elif word == 'assign':
        node.op(core.ASSIGN, core.UID + bytes([2, 2, 0]))
    elif word in IMAGES:
        node.op(core.ERASE, core.erase_request(IMAGES[word]))
    elif word == 'chunks but one':
        core.stream(node, IMAGES[_offered(did) or 'one'], skip=(1,))
    elif word == 'chunks':
        core.stream(node, IMAGES[_offered(did) or 'one'])
    elif word == 'verify':
        return bool(node.op(core.VERIFY)[0])
    elif word in RECORDS:
        node.took(core.RECORD, struct.pack('>H', 0) + RECORDS[word])
    elif word in ('seal', 'seal and keep'):
        return node.took(core.SEAL, bytes([core.PERSIST]) if word == 'seal and keep' else b'')[0]
    elif word == 'go':
        node.op(core.GO, SESSION)
    elif word == 'a byte of RAM goes':
        node.write(core.RUN_BASE + 700, bytes([node.read(core.RUN_BASE + 700, 1)[0] ^ 0xFF]))
    return None


#: What is told a node, in no order: a master's words, and RAM that loses a byte by itself.
WORDS = ('hold', 'assign', 'one', 'other', 'chunks but one', 'chunks', 'verify', *RECORDS, 'seal', 'seal and keep',
         'go', 'a byte of RAM goes')


def _offered(did):
    """The image a node that heard `did` was offered last once it had a unit, or None."""
    named = did.index('assign') if 'assign' in did else len(did)
    return next((w for w in reversed(did[named:]) if w in IMAGES), None)


def _told(did):
    """The record a node that heard `did` was told since the image it was offered last, or None."""
    since = len(did) - 1 - did[::-1].index(_offered(did)) if _offered(did) else 0
    return next((w for w in reversed(did[since:]) if w in RECORDS), None)


def _faults(node, did, was, answer):
    """What is wrong with `node` once it heard `did`, `was` its state before the last word and `answer` its answer."""
    state, word, image = node.state, did[-1], IMAGES.get(_offered(did) or '')
    whole = image is not None and zlib.crc32(node.read(core.RUN_BASE, SIZE)) == zlib.crc32(image)
    hurt = 'a byte of RAM goes' in did
    record = RECORDS.get(_told(did) or '', b'')
    if node.go and state != core.SEALED:
        yield 'goes, and is not sealed'
    if state == core.SEALED and not (whole or hurt):
        yield 'is sealed over another image than the one offered'
    if state == core.SEALED and node.read(core.RECORD_BASE, len(record)) != record:
        yield 'is sealed, and the record told is not in its flash'
    if word == 'verify' and answer != (state >= core.VERIFIED):
        yield 'answers verify %s and stands %d' % (answer, state)
    if word == 'verify' and answer and state < was:
        yield 'is taken back from %d to %d by a question it answers yes' % (was, state)
    if word.startswith('seal') and answer != (was >= core.VERIFIED):
        yield 'answers seal %s from %d' % (answer, was)


def _key(node, did):
    """All that tells one state of the node from another: what it says, its memories, and the record it was told."""
    return (node.op(core.STATE), node.op(core.MISSING), node.go, zlib.crc32(node.read(core.RUN_BASE, SIZE)),
            zlib.crc32(node.read(core.RECORD_BASE, 64)), node.read(core.STORE_BASE, 16), _told(did), 'hold' in did)


#: More states than a node has: the walk ends by itself, every one met.
MOST = 4000


def walked(lib, most=MOST):
    """(states met, ops told, what was wrong) with every word told in every state a node comes to from blank."""
    met, told, wrong, ahead = set(), 0, {}, deque([()])
    while ahead and len(met) < most:
        before = ahead.popleft()
        for word in WORDS:
            node, did = core.Node(lib), (*before, word)
            for i, w in enumerate(before):
                _said(node, before[:i], w)
            was = node.state
            answer = _said(node, before, word)
            told += 1
            for fault in _faults(node, did, was, answer):
                wrong.setdefault(fault, did)
            key = _key(node, did)
            if key not in met:
                met.add(key)
                ahead.append(did)
    return len(met), told, wrong


def test_every_op_from_every_state(report, node):
    """A node is what its state says, whatever it is told and in whatever order: sealed only over the image
    offered and the record told, gone only while sealed, and no question it answers yes takes it back."""
    met, told, wrong = walked(node.lib)
    print('      %d states met, %d ops told' % (met, told))
    for fault, did in wrong.items():
        print('      %s: %s' % (fault, ', '.join(did)))
    report.check('every op from every state a node comes to: it is what its state says', met < MOST and not wrong,
                 '; '.join(wrong) or '%d states' % met)
