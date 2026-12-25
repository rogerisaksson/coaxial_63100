#!/usr/bin/env python3
"""The bootloader's state host as the C that will run, on byte-array flash and RAM."""
import struct
import sys
import zlib

from boot_node_kit import (ASSIGN, ASSIGNED, BLANK, CHUNK, CHUNK_OP, DUMP, ERASE, erase_request, ERASED, GO,
                           HAND_MAGIC, HEADER_OFFSET, HELD, HOLD, image, missing, Node, PERSIST, RECORD, RECORD_BASE,
                           run, RUN_BASE, RUN_BYTES, SEAL, SEAL_MAGIC, SEALED, sealed, SESSION, session, STATE, STAY,
                           STAY_MAGIC, STORE_BASE, stream, TYPE, UID, UNIT_BLANK, VERIFIED, VERIFY, VERSION, WHO,
                           WORD)
from boot_states_kit import test_every_op_from_every_state


def test_a_blank_node(report, node):
    """Fresh from reset: blank, unit 247, no application, silent to a
    broadcast and to a question that is not its own."""
    report.check('a fresh node is blank at unit 247, no application',
                 node.state == BLANK and node.unit == UNIT_BLANK and not node.valid)
    report.check('hold is a broadcast: no reply, and the node stays',
                 node.op(HOLD, struct.pack('>I', SESSION)) == b'' and node.state == HELD)
    report.check('who with no prefix is answered by every node: uid, type, state, unit',
                 node.op(WHO, b'\x00') == UID + bytes([TYPE, HELD, UNIT_BLANK]))
    report.check('who with a prefix that is not this node is silence',
                 node.op(WHO, bytes([12, 0xFF, 0x00])) == b'')
    report.check('who with 13 bits of the right prefix is answered',
                 node.op(WHO, bytes([13, 0x10, 0x11])) != b'')
    report.check('and 13 bits with the last one wrong is silence',
                 node.op(WHO, bytes([13, 0x10, 0x19])) == b'')
    report.check('assign to another uid is silence',
                 node.op(ASSIGN, bytes(12) + bytes([2, 2, 0])) == b'' and node.unit == UNIT_BLANK)
    report.check('assign to unit 0 is refused in words',
                 node.took(ASSIGN, UID + bytes([0, 2, 0])) == (False, 'a unit is 1..246 - 0 is broadcast and 247 is every blank node'))
    report.check('assign to this uid takes, and the node answers to its unit',
                 node.took(ASSIGN, UID + bytes([2, 2, 1])) == (True, '') and node.unit == 2
                 and node.state == ASSIGNED and node.lib.boot_h_terminates() == 1)
    report.check('state says so: state, type, unit, position, 0 of 0 chunks, no app, the uid',
                 node.op(STATE) == bytes([ASSIGNED, TYPE, 2, 2]) + struct.pack('>II', 0, 0) + b'\x00' + UID
                 + struct.pack('>II', 0, 0) + bytes([1, VERSION]))


def test_an_image_streamed(report, node):
    """The happy path: erase, every chunk once, verify, record, seal, go."""
    img = image(3 * CHUNK * 100 + 17)               # 301 chunks, a ragged last one
    record = bytes(range(256)) * 3
    ok, crc = session(node, img, record)
    report.check('every chunk landed and the crc is the master\'s',
                 ok == 1 and crc == zlib.crc32(img) and node.state == VERIFIED)
    report.check('the image is still INVALID before the seal: its first word is erased',
                 not node.valid and node.read(RUN_BASE, 4) == b'\xff' * 4)
    report.check('the rest of the image is in RAM already',
                 node.read(RUN_BASE + WORD, len(img) - WORD) == img[WORD:])
    report.check('nothing was written twice: one RAM word per 32 bytes less the first, no flash',
                 node.writes == (len(img) + WORD - 1) // WORD - 1 and node.programs == 0
                 and node.erases == 0)
    report.check('seal programs the record and writes the first word; the image is valid',
                 node.took(SEAL) == (True, '') and node.valid and node.state == SEALED
                 and node.read(RUN_BASE, WORD) == img[:WORD]
                 and node.read(RECORD_BASE, len(record)) == record)
    report.check('without persist the store is untouched: the record costs the only flash',
                 node.programs == len(record) // WORD and node.erases == 1
                 and node.read(STORE_BASE, 4) == b'\xff' * 4)
    report.check('state names the image RAM holds verified: its size and crc',
                 node.op(STATE)[-10:] == struct.pack('>IIBB', len(img), zlib.crc32(img), 0, VERSION))
    report.check('go for the session sets the jump; nothing is answered',
                 node.op(GO, struct.pack('>I', SESSION)) == b'' and node.go)
    report.check('dump pages the record back, 224 bytes at a time',
                 node.op(DUMP, struct.pack('>H', 224)) == struct.pack('>H', 224) + record[224:448])


def test_the_same_image_offered_again(report, node):
    """Nothing on the node is versioned: the master offers an image by
    its checksum and a record by its bytes, and a node holding exactly
    those keeps them and programs nothing."""
    img = image(5 * CHUNK + 40)
    record = bytes(range(200))
    session(node, img, record)
    node.took(SEAL)
    node.reboot()
    ok, crc = session(node, img, record)
    report.check('the image offered is the one RAM held through the reset: verified at once',
                 node.erases == 0 and ok == 1 and crc == zlib.crc32(img)
                 and node.state == VERIFIED and 'kept' in node.said, node.said)
    report.check('the stream landed on a whole image: nothing missing, nothing written',
                 missing(node) == [] and node.programs == 0 and node.writes == 0)
    report.check('seal with the record already in flash writes nothing and seals',
                 node.took(SEAL) == (True, '') and node.state == SEALED
                 and node.programs == 0 and node.erases == 0 and node.valid)
    report.check('go for the session sets the jump',
                 node.op(GO, struct.pack('>I', SESSION)) == b'' and node.go)
    node.reboot()
    session(node, img, bytes(range(200, 0, -1)))
    report.check('a different record with the same image: the record sector alone is rewritten',
                 node.took(SEAL) == (True, '') and node.erases == 1
                 and node.programs == (200 + WORD - 1) // WORD
                 and node.read(RECORD_BASE, 200) == bytes(range(200, 0, -1)))
    node.reboot()
    other = image(5 * CHUNK + 40, version=8)
    ok, crc = session(node, other, record)
    report.check('a different image of the same size: streamed into RAM as ever, no flash',
                 node.erases == 0 and ok == 1 and crc == zlib.crc32(other)
                 and node.writes == (len(other) + WORD - 1) // WORD - 1)


def test_chunks_lost_and_resent(report, node):
    """Broadcast loses frames: the bitmap names them, the master re-sends
    only those, a repeat is not programmed again."""
    img = image(50 * CHUNK)
    node.op(HOLD, struct.pack('>I', SESSION))
    node.op(ASSIGN, UID + bytes([2, 2, 0]))
    node.op(ERASE, erase_request(img))
    stream(node, img, skip=(0, 7, 49))
    report.check('missing names exactly the chunks that were skipped',
                 missing(node) == [0, 7, 49])
    report.check('verify says no while chunks are missing',
                 node.op(VERIFY)[0] == 0 and node.state == ERASED)
    writes = node.writes
    stream(node, img)                                  # everything again
    report.check('the repeats were not written again: only the three missing cost words',
                 node.writes == writes + 7 * 2 + 7 - 1 and missing(node) == [])
    ok, crc = struct.unpack('>BI', node.op(VERIFY))
    report.check('and now it verifies', ok == 1 and crc == zlib.crc32(img))


def test_seal_before_verify_is_refused(report, node):
    img = image(20 * CHUNK)
    node.op(HOLD, struct.pack('>I', SESSION))
    node.op(ASSIGN, UID + bytes([2, 2, 0]))
    node.op(ERASE, erase_request(img))
    stream(node, img, skip=(3,))
    report.check('seal before verify is refused in words, and the first word stays erased',
                 node.took(SEAL) == (False, 'the image is not verified - verify first, and it must say ok')
                 and node.read(RUN_BASE, 4) == b'\xff' * 4 and not node.valid)
    report.check('go before seal is refused on the console, and no jump',
                 node.op(GO, struct.pack('>I', SESSION)) == b'' and not node.go
                 and node.said == 'boot: not sealed - staying')


def test_the_master_dies(report, node):
    """A stream that stops leaves an invalid image; the next erase starts
    over, and a chunk before an erase is ignored."""
    img = image(30 * CHUNK)
    node.op(HOLD, struct.pack('>I', SESSION))
    node.op(ASSIGN, UID + bytes([2, 2, 0]))
    node.op(ERASE, erase_request(img))
    stream(node, img, skip=range(15, 30))
    report.check('half an image is not an application',
                 not node.valid and node.state == ERASED and len(missing(node)) == 15)
    node.op(ERASE, erase_request(img))
    report.check('the next erase forgets it all: nothing held, no flash touched',
                 node.erases == 0 and missing(node) == list(range(30)) and node.state == ERASED)
    fresh = Node(node.lib)
    fresh.op(CHUNK_OP, struct.pack('>H', 0) + img[:CHUNK])
    report.check('a chunk with no erase behind it is ignored',
                 fresh.state == BLANK and fresh.writes == 0)


def test_a_wrong_crc_and_a_wrong_type(report, node):
    img = image(10 * CHUNK)
    node.op(HOLD, struct.pack('>I', SESSION))
    node.op(ASSIGN, UID + bytes([2, 2, 0]))
    node.op(ERASE, struct.pack('>BIIH', TYPE, len(img), zlib.crc32(img) ^ 1, 10))
    stream(node, img)
    ok, crc = struct.unpack('>BI', node.op(VERIFY))
    report.check('a wrong crc: verify says no and reports what it summed',
                 ok == 0 and crc == zlib.crc32(img) and node.state == ERASED)
    other = Node(node.lib)
    other.op(HOLD, struct.pack('>I', SESSION))
    other.op(ASSIGN, UID + bytes([2, 2, 0]))
    other.op(ERASE, struct.pack('>BIIH', TYPE + 1, len(img), zlib.crc32(img), 10))
    report.check('an erase for another type is ignored: no erase, still assigned',
                 other.erases == 0 and other.state == ASSIGNED)
    other.op(ERASE, struct.pack('>BIIH', TYPE, RUN_BYTES + 1, 0, 1))
    report.check('an image that does not fit is refused on the console',
                 other.erases == 0 and other.said == 'boot: an erase named an image that does not fit')


def test_the_debuggers_way_in(report, node):
    """An image written straight to RAM - a debugger's load - is valid by
    the four tests, and a wrong one is not."""
    img = image(5 * CHUNK)
    node.write(RUN_BASE, img)
    report.check('an image the debugger wrote is valid', node.valid)
    for what, bad in (('a stack pointer outside DTCM', struct.pack('<I', 0x30000000)),
                      ('an even reset vector', struct.pack('<II', 0x20010000, RUN_BASE + 0x1000)),):
        node.write(RUN_BASE, bad)
        report.check('%s is not an application' % what, not node.valid)
        node.write(RUN_BASE, img[:8])
    node.write(RUN_BASE + HEADER_OFFSET + 12, struct.pack('<I', TYPE + 1))
    report.check('another type\'s header is not an application', not node.valid)
    node.write(RUN_BASE + HEADER_OFFSET + 12, struct.pack('<I', TYPE))
    report.check('and stay from the bootloader itself is refused in words',
                 node.took(STAY) == (False, 'this node is in its bootloader already'))


def test_faults(report, node):
    img = image(6 * CHUNK)
    node.op(HOLD, struct.pack('>I', SESSION))
    node.op(ASSIGN, UID + bytes([2, 2, 0]))
    node.op(ERASE, erase_request(img))
    stream(node, img)
    node.op(VERIFY)
    node.lib.boot_h_fail_program(RUN_BASE)
    report.check('a first word that will not program leaves the image invalid, in words',
                 node.took(SEAL) == (False, 'the first word did not program - the image stays invalid')
                 and not node.valid)
    node.lib.boot_h_fail_program(0)
    report.check('a record for an unassigned node is refused in words',
                 Node(node.lib).took(RECORD, b'\x00\x00' + b'x' * 8)
                 == (False, 'a record goes to an assigned node - assign first'))
    report.check('an unknown op is refused in words',
                 node.took(99) == (False, 'no such boot op - PROTOCOL.md lists 0..12'))


def test_the_store(report, node):
    """Flash is written only where its seal names another image: persist
    copies RAM behind a seal written last, and a power-up with no master
    runs the store's copy after its CRC says it is whole."""
    img = image(40 * CHUNK + 9)
    words = (len(img) + WORD - 1) // WORD
    report.check('seal with persist writes the store: the image, then its seal',
                 sealed(node, img, bytes([PERSIST])) == (True, '')
                 and node.read(STORE_BASE + WORD, len(img)) == img
                 and struct.unpack('<IIII', node.read(STORE_BASE, 16))
                 == (SEAL_MAGIC, len(img), zlib.crc32(img), TYPE)
                 and node.programs == words + 1, '%d programs' % node.programs)
    node.reboot()
    report.check('the same image sealed with persist again writes nothing: the checksum is the gate',
                 sealed(node, img, bytes([PERSIST])) == (True, '')
                 and node.programs == 0 and node.erases == 0 and node.writes == 0)
    node.power_cycle()
    report.check('a power-up: RAM is noise, so the slot names nothing, and the store is copied',
                 not node.valid and node.ready() and node.valid
                 and node.read(RUN_BASE, len(img)) == img and node.writes == words
                 and node.hand()[-2:] == (len(img), zlib.crc32(img)))
    node.power_cycle()
    ok, _crc = session(node, img)
    report.check('a master offering the stored image: copied, verified at once, nothing streamed',
                 ok == 1 and 'stored' in node.said and node.writes == words
                 and node.programs == 0, node.said)
    node.write(STORE_BASE + WORD + 700, b'\x00')
    node.power_cycle()
    report.check('a torn store is not an image: nothing runs', not node.ready())
    node.write(STORE_BASE + WORD + 700, img[700:701])
    node.write(STORE_BASE, b'\xff' * WORD)
    node.power_cycle()
    report.check('a store with no seal holds nothing', not node.ready())


def test_a_warm_reset(report, node):
    """RAM survives a reset: the slot's size and crc name the image, and a
    CRC over RAM decides - no copy, no master."""
    img = image(12 * CHUNK)
    sealed(node, img)
    node.reboot()
    report.check('the slot names RAM\'s image: ready without a word written',
                 node.ready(len(img), zlib.crc32(img)) and node.writes == 0
                 and node.hand()[-2:] == (len(img), zlib.crc32(img)))
    node.reboot()
    report.check('a slot naming another crc falls to the store, and an empty store runs nothing',
                 not node.ready(len(img), zlib.crc32(img) ^ 1))


def test_the_handover(report, node):
    """What the application is handed: this run's assign; a warm reset's own identity, since
    nobody renamed it; and after a power-up with no master no unit at all - 247 is a blank
    node in its bootloader, and an application answering there was taken for one."""
    img = image(9 * CHUNK)
    named = (len(img), zlib.crc32(img))
    sealed(node, img, bytes([PERSIST]))
    report.check('an assign is handed over: its unit, position and flags, the image named',
                 node.hand() == (HAND_MAGIC, 0, 2, 2, 0) + named, node.hand())
    node.reboot()
    slot = (HAND_MAGIC, STAY_MAGIC, 3, 4, 1) + named
    report.check('a warm reset with no master keeps the slot\'s identity',
                 node.ready(*named) and node.hand(slot) == (HAND_MAGIC, 0, 3, 4, 1) + named,
                 node.hand(slot))
    node.power_cycle()
    report.check('a power-up with no master hands no unit: the application keeps its own',
                 node.ready() and node.unit == UNIT_BLANK
                 and node.hand() == (HAND_MAGIC, 0, 0, 0, 0) + named, node.hand())


def test_persist_fails(report, node):
    img = image(8 * CHUNK)
    session(node, img)
    node.lib.boot_h_fail_program(STORE_BASE)
    report.check('a seal word that will not program is refused in words; the node stays verified',
                 node.took(SEAL, bytes([PERSIST]))
                 == (False, 'the store did not program - seal again, or without persist to run '
                            'from RAM alone') and node.state == VERIFIED)
    node.lib.boot_h_fail_program(0)
    report.check('and sealed again it persists, the RAM image already whole',
                 node.took(SEAL, bytes([PERSIST])) == (True, '') and node.state == SEALED
                 and struct.unpack('<I', node.read(STORE_BASE, 4))[0] == SEAL_MAGIC)


def test_crc32_is_the_ieee_one(report, node):
    data = bytes(range(256)) * 9
    report.check('the core\'s CRC-32 is zlib\'s',
                 node.lib.boot_h_crc32(data, len(data)) == zlib.crc32(data))


ROSTER = (test_a_blank_node, test_an_image_streamed, test_the_same_image_offered_again,
          test_chunks_lost_and_resent,
          test_seal_before_verify_is_refused, test_the_master_dies,
          test_a_wrong_crc_and_a_wrong_type, test_the_debuggers_way_in, test_faults,
          test_the_store, test_a_warm_reset, test_the_handover, test_persist_fails,
          test_crc32_is_the_ieee_one, test_every_op_from_every_state)


if __name__ == '__main__':
    sys.exit(run(ROSTER))
