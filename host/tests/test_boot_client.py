#!/usr/bin/env python3
"""The host's bootloader client and front door against the C core: Boot's shapes, load, open()."""
import ctypes
import struct
import sys
import time
import types
import zlib

from boot_node_kit import (CHUNK, CHUNK_OP, HAND, SEAL_MAGIC, SEALED, SESSION, STATE, STAY, STORE_BASE, TYPE,
                            UID, UNIT_BLANK, image, run)

#: Where the handover slot keeps the bootloader's version (boot_hand_t.boot), and the word that says a
#: bootloader wrote it (boot_hand_t.told, BOOT_TOLD_MAGIC).
HAND_BOOT_AT, HAND_TOLD_AT, TOLD = 11, 20, 0x444C4F54
#: What a running application answers an op only a bootloader takes (cmd_boot.c): `u8 took` 0, the words.
REFUSED = b'only the bootloader takes an image - send stay, and the master finds this node there'


class Wire:
    """A board for the host's own client, coaxial.devices.boot.Boot: each 0x6E
    request handed to boot_pdu as the bootloader's link hands it over."""

    unit = 2

    def __init__(self, lib):
        self.lib = lib

    def _pdu(self, payload):
        out = ctypes.create_string_buffer(253)
        n = self.lib.boot_h_pdu(bytes(payload), len(payload), out, 253)
        return n, out.raw[:max(n, 0)]

    def request(self, function, payload=b'', exact_payload=None, timeout=None,
                reply_shape=None):
        from coaxial import errors
        n, reply = self._pdu(payload)
        if n == -1:
            raise errors.NoReplyError('silence')
        if n < 0:
            raise errors.ModbusException(self.unit, function, 1 if n == -2 else 4)
        return reply

    def broadcast(self, function, payload=b'', settle=0.05):
        self._pdu(payload)


def test_the_hosts_client(report, node):
    """The master's client, byte for byte against the C: the replies carry
    the fields alone, as the application's do, and every shape parses."""
    from coaxial import errors
    from coaxial.devices.boot import Boot
    boot = Boot(Wire(node.lib))
    img = image(30 * CHUNK + 5)
    record = bytes(range(250))
    boot.hold(SESSION)
    who = boot.who()
    report.check('who parses: the uid, the type, held, the blank unit',
                 who == {'uid': UID.hex(), 'type': TYPE, 'state': 'held', 'unit': UNIT_BLANK}, who)
    report.check('a prefix that is not this node is silence, None to the client',
                 boot.who(8, b'\xff') is None)
    report.check('assign takes', boot.assign(UID.hex(), 2, 2) is True)
    state = boot.flash(TYPE, img, record, persist=True)
    report.check('the whole sequence through the client, persisted: sealed, valid, the image named',
                 state['state'] == 'sealed' and state['valid'] and state['unit'] == 2
                 and state['image'] == (len(img), zlib.crc32(img)) and state['flags'] == 0, state)
    report.check('missing parses a bitmap: nothing missing', boot.missing() == [])
    report.check('dump parses a page of the record', boot.dump(224) == (224, record[224:250] + b'\xff' * 198))
    try:
        boot.stay()
        said = None
    except errors.RigError as exc:
        said = str(exc)
    report.check('stay is refused in the node\'s own words', said == 'this node is in its bootloader already', said)


class Bench:
    """A transport with one node on it: its application answering `unit`
    (device 11 state and stay, the rest refused in words; its gates' state, MOE
    as `armed`) until stay, then the C bootloader, and after go the application
    again, running what the bootloader verified. `chunks` counts the chunks a
    master streamed."""

    port, baud, time_scale = 'bench', 115200, 1.0
    #: Whether the node's stage is armed: MOE, the gate state's second flag.
    armed = False

    def __init__(self, lib, unit, running):
        self.lib, self.unit, self.running = lib, unit, running
        self.in_app, self.frames, self.chunks = True, 0, 0

    def _app(self, unit, payload):
        from coaxial import errors
        from coaxial.comm import protocol
        from coaxial.devices.gate_drivers import STATE_HEAD_BYTES
        if unit == self.unit and payload[:2] == bytes([protocol.DEVICE_GATE_DRIVERS, protocol.GateOp.STATE]):
            return bytes([0x02 if self.armed else 0x00]) + bytes(STATE_HEAD_BYTES - 1)
        if unit != self.unit or payload[:1] != b'\x0b':
            raise errors.NoReplyError('silence')
        if payload[1] == STATE:
            return (bytes([SEALED, TYPE, self.unit, 3]) + struct.pack('>II', 0, 0) + b'\x01'
                    + UID + struct.pack('>II', *self.running) + b'\x01')
        if payload[1] != STAY:
            return bytes([0, len(REFUSED)]) + REFUSED
        self.in_app = False                     # stay: the reset, RAM kept, and the gate on what the slot names
        self.lib.boot_h_reboot()
        self.lib.boot_h_ready(*self.running)
        return b'\x01'

    def _core(self, payload):
        out = ctypes.create_string_buffer(253)
        return self.lib.boot_h_pdu(bytes(payload), len(payload), out, 253), out

    def request(self, unit, function, payload=b'', exact_payload=None, timeout=None,
                reply_shape=None):
        from coaxial import errors
        self.frames += 1
        if self.in_app:
            return self._app(unit, payload)
        if unit != self.lib.boot_h_unit():
            raise errors.NoReplyError('silence')
        n, out = self._core(payload)
        if n == -1:
            raise errors.NoReplyError('silence')
        if n < 0:
            raise errors.ModbusException(unit, function, 4)
        return out.raw[:n]

    def broadcast(self, function, payload=b'', settle=0.05):
        self.frames += 1
        self.chunks += payload[1:2] == bytes([CHUNK_OP])
        if self.in_app:
            return
        self._core(payload)
        if self.lib.boot_h_go():
            slot = ctypes.create_string_buffer(32)
            self.lib.boot_h_hand(slot)
            self.running = struct.unpack(HAND, slot.raw[:struct.calcsize(HAND)])[-2:]
            self.in_app = True

    @staticmethod
    def sleep(seconds):
        time.sleep(seconds)


def test_the_host_loads_its_image(report, node):
    """The old-firmware, new-host case: a node running another image takes
    the host's through its bootloader - its unit, position and termination
    given back, the store keeping it - and one running it already, or one
    a debugger started, is left alone."""
    from coaxial.devices import boot
    from coaxial.devices.board import Board
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    img, old = image(20 * CHUNK + 3), image(20 * CHUNK + 3, version=6)
    bench = Bench(node.lib, 3, (len(old), zlib.crc32(old)))
    board = Board(bench, unit=3)
    was = boot.stale(board, img)
    boot.load(board, img)
    report.check('another image running: loaded, and the application names the host\'s',
                 was == (len(old), zlib.crc32(old))
                 and bench.running == (len(img), zlib.crc32(img)) and bench.in_app)
    report.check('its unit, position and termination given back through assign',
                 node.unit == 3 and node.lib.boot_h_terminates() == 1
                 and node.op(STATE)[3] == 3)
    report.check('and the store keeps it, sealed',
                 struct.unpack('<III', node.read(STORE_BASE, 12))
                 == (SEAL_MAGIC, len(img), zlib.crc32(img)))
    frames = bench.frames
    report.check('running the host\'s image already: one state read, nothing loaded',
                 boot.stale(board, img) is None and bench.frames == frames + 1)
    bench.running = (0, 0)
    report.check('started by a debugger (no image named): left alone',
                 boot.stale(board, img) is None and bench.in_app)
    bench.running = (len(img), zlib.crc32(img))
    newer = image(20 * CHUNK + 3, version=8)
    board.boot.stay()
    blank = Board(bench, unit=UNIT_BLANK).boot
    blank.hold(SESSION)
    blank.assign((blank.who() or {'uid': UID.hex()})['uid'], 3, 3)
    board.boot.erase(TYPE, newer)
    for index, piece in enumerate(boot.chunks_of(newer)[:9]):
        board.boot.chunk(index, piece)
    report.check('a load that stopped leaves its node assigned: silent at the blank unit, waiting at its own',
                 blank.who() is None and boot.waiting(bench, 3) == TYPE and not bench.in_app)
    state = boot.from_bootloader(bench, newer, 3, 3)
    report.check('and the next load finds it there and is taken whole',
                 state['image'] == (len(newer), zlib.crc32(newer)) and bench.in_app, state['image'])
    report.check('an application is not taken for a node that waits: asked, the application runs on',
                 boot.waiting(bench, 3) is None and boot.resumed(bench, 3) is None and bench.in_app)


def _stopped(bench, img, chunks=None):
    """A load of `img` onto the bench's node begun and left: stay, held, assigned, erased, and `chunks` of its
    chunks streamed - all of them, verified and sealed, never sent go, where none is given."""
    from coaxial.devices import boot
    from coaxial.devices.board import Board
    node, blank = Board(bench, unit=bench.unit).boot, Board(bench, unit=UNIT_BLANK).boot
    node.stay()
    blank.hold(SESSION)
    blank.assign((blank.who() or {'uid': UID.hex()})['uid'], bench.unit, 3)
    if chunks is None:
        return node.flash(TYPE, img)
    node.erase(TYPE, img)
    for index, piece in enumerate(boot.chunks_of(img)[:chunks]):
        node.chunk(index, piece)
    return node.state()


def test_a_stopped_load_is_put_back(report, node):
    """A node a stopped load left in its bootloader at its unit is run again on the image it names, nothing
    streamed: the one before out of its store where RAM was torn, its own where it was sealed and never sent
    go; and where neither holds one it waits for a load, as a blank node does."""
    from coaxial.devices import boot
    from coaxial.devices.board import Board
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    old, newer, third = (image(20 * CHUNK + 3, version=at) for at in (6, 8, 9))
    named = [(len(img), zlib.crc32(img)) for img in (old, newer, third)]
    bench = Bench(node.lib, 3, (0, 0))
    boot.load(Board(bench, unit=3), old)
    streamed = bench.chunks
    torn = _stopped(bench, newer, 9)
    back = boot.resumed(bench, 3)
    report.check('cut while chunks stream: the node names the image before, and is put back on it out of its '
                 'store, nothing streamed',
                 torn['state'] == 'erased' and torn['image'] == named[0] and back is not None
                 and back['image'] == named[0] and bench.running == named[0] and bench.in_app
                 and bench.chunks == streamed + 9, (torn['state'], bench.running, bench.chunks - streamed))
    sealed = _stopped(bench, newer)
    streamed = bench.chunks
    waits = boot.waiting(bench, 3)
    back = boot.resumed(bench, 3)
    report.check('sealed and never sent go: found in its bootloader by the op an application refuses, and run '
                 'on the image it sealed, nothing streamed, the store as it was',
                 sealed['state'] == 'sealed' and waits == TYPE and back is not None and bench.running == named[1]
                 and bench.in_app and bench.chunks == streamed
                 and struct.unpack('<III', node.read(STORE_BASE, 12)) == (SEAL_MAGIC,) + named[0], bench.running)
    _stopped(bench, third, 9)
    report.check('cut on an image only RAM held: neither RAM nor the store holds what the node names - nothing '
                 'to go back to, and the node waits for a load',
                 boot.resumed(bench, 3) is None and not bench.in_app and boot.waiting(bench, 3) == TYPE)
    state = boot.from_bootloader(bench, third, 3, 3)
    report.check('which it takes whole', state['image'] == named[2] and bench.in_app, state['image'])


def test_the_front_door_owns_the_image(report, node):
    """Coaxial63100.open()'s step on a real board, the answer stated yes: another image is loaded
    and said on stderr; a shared board is refused in words, not reset (test_board_image.py holds
    the question's other answers)."""
    import contextlib
    import io as _io
    from coaxial.comm.protocol import PROTO
    from coaxial import Coaxial63100
    import os
    import tempfile
    from coaxial.devices import boot, loads
    from coaxial.devices.board import Board
    from coaxial.errors import RigError
    from coaxial.comm.session import Origin
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    img, old = image(12 * CHUNK), image(12 * CHUNK, version=5)
    real_host_image = boot.host_image
    boot.host_image = lambda: ('build/Debug/coaxial_63100.elf', img)
    kept, folder = os.environ.get(loads.ENV), tempfile.TemporaryDirectory()
    os.environ[loads.ENV] = os.path.join(folder.name, 'loads.jsonl')     # the suite's own record, not the desk's
    try:
        # A broker's count holds this session too: two is another's, one this rig's alone.
        for label, counted, shared in (('COM9 - shared', None, True), ('COM9 - shared', 2, True),
                                       ('COM9 - shared', 1, False), ('COM9', None, False)):
            rig = Coaxial63100(port='COM9', unit=3, own_image='yes')
            bench = Bench(node.lib, 3, (len(old), zlib.crc32(old)))
            if counted is not None:
                setattr(bench, 'clients', lambda count=counted: count)
            rig.session = types.SimpleNamespace(attached=Board(bench, unit=3), close=lambda: None)
            rig._origin = Origin(True, 'COM9', 115200, None, label, 'debug probe', 3)
            said = _io.StringIO()
            try:
                with contextlib.redirect_stderr(said):
                    rig.board.probe = lambda tries=3: dict(zip(('proto_major', 'proto_minor'), PROTO), firmware='0.0.7')
                    rig._own_image()
                refused = None
            except RigError as exc:
                refused = str(exc)
            if shared:
                report.check('a shared board running another image: refused in words, not reset',
                             refused is not None and 'other session shares the board' in refused
                             and bench.in_app and bench.running[1] == zlib.crc32(old), refused)
            else:
                report.check('an unshared one: loaded, said on stderr, recorded',
                             refused is None and rig.image_loaded == ('build/Debug/coaxial_63100.elf', True)
                             and bench.running == (len(img), zlib.crc32(img))
                             and 'loading this checkout' in said.getvalue(), (refused, said.getvalue()))
    finally:
        boot.host_image = real_host_image
        os.environ.pop(loads.ENV)
        if kept is not None:
            os.environ[loads.ENV] = kept
        folder.cleanup()


def test_a_node_left_blank_is_run_again(report, node):
    """A node an application's stay left blank at 247, its master gone before it gave a unit, still names the
    image it ran: given its unit and run again on it, nothing streamed. A blank part names none."""
    from coaxial.devices import boot
    from coaxial.devices.board import Board
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    old = image(20 * CHUNK + 3, version=6)
    bench = Bench(node.lib, 3, (0, 0))
    bench.in_app = False
    report.check('a blank part names no image: none to run again, the part left for a load',
                 boot.revived(bench, 3) is None and not bench.in_app)
    bench.in_app = True
    boot.load(Board(bench, unit=3), old)
    streamed = bench.chunks
    Board(bench, unit=3).boot.stay()
    left = Board(bench, unit=UNIT_BLANK).boot.state()
    back = boot.revived(bench, 3)
    report.check('left blank by a stay, the image it ran still named: given its unit and run again on it, '
                 'nothing streamed',
                 left['state'] == 'blank' and left['image'] == (len(old), zlib.crc32(old)) and back is not None
                 and back['image'] == left['image'] and bench.in_app and bench.chunks == streamed
                 and node.unit == 3, (left['state'], left['image'], bench.chunks - streamed))


class Silent:
    """A port nothing answers on."""

    baud, time_scale = 115200, 1.0

    def request(self, unit, function, payload=b'', exact_payload=None, timeout=None, reply_shape=None):
        from coaxial import errors
        raise errors.NoReplyError('silence')

    def close(self):
        """Nothing held."""


def test_a_bootloader_is_no_absent_board(report, node):
    """A port no application answers on is asked for a bootloader before any fallback: one that answers there
    is a board to recover, named with its port; silence falls back as before. None named, the debug probes are
    asked; a port named is asked alone."""
    from coaxial.comm import ports, session as sessionmod
    from coaxial.errors import BootloaderError
    bench = Bench(node.lib, 3, (0, 0))
    bench.in_app = False
    setattr(bench, 'close', lambda: None)
    kept = (ports.kinds, ports.discover, ports.probe, ports.Transport)
    ports.kinds, ports.discover = (lambda: [('COM9', ports.PROBE), ('COM8', ports.SERIAL)]), (lambda *a, **kw: (None, None))
    ports.probe = lambda *a, **kw: False
    asked, found, named, fell = [], None, None, None
    try:
        ports.Transport = lambda device, baud: asked.append(device) or bench
        try:
            sessionmod.open_session(unit=3, only=ports.PROBE)
        except BootloaderError as exc:
            found = (exc.port, str(exc))
        try:
            sessionmod.open_session('COM7', unit=3, only=ports.PROBE)
        except BootloaderError as exc:
            named = exc.port
        ports.Transport = lambda device, baud: Silent()
        _session, fell = sessionmod.open_session(unit=3, only=ports.PROBE)
    finally:
        ports.kinds, ports.discover, ports.probe, ports.Transport = kept
    report.check('a bootloader answers where no application does: the open is refused as a board to recover, '
                 'the port named - none named the debug probe\'s asked, no other serial device; one named, it alone',
                 found is not None and found[0] == 'COM9' and 'answers from the bootloader' in found[1]
                 and named == 'COM7' and asked == ['COM9', 'COM7'], (found, named, asked))
    report.check('silence on every port falls back as before, labelled',
                 fell is not None and (not fell.real or fell.kind == 'emulator'), fell)


def test_a_waiting_nodes_port_is_opened_once(report, _node):
    """A node that waits in its bootloader, opened by the rig: its port opened once and let go, for a second open of a
    serial port is refused; on a bus this process has open, that bus's own transport, and left open."""
    from unittest import mock
    from coaxial import Coaxial63100, rig as front
    from coaxial.errors import ConnectError
    ports, took = [], []

    class Port(Silent):
        def __init__(self, _device, baud):
            if any(port.held for port in ports):
                raise ConnectError('in use')
            self.baud, self.held = baud, True
            ports.append(self)

        def close(self):
            self.held = False

        def set_baud(self, baud):
            self.baud = baud

    with mock.patch.multiple(front, Transport=Port), mock.patch.object(front.bootmod, 'to_bootloader', lambda port: port.baud), \
            mock.patch.object(Coaxial63100, '_from_bootloader', lambda _rig, port, _baud, _at: took.append(port) or True):
        ran = Coaxial63100(port='COM9', unit=3)._load_blank()
        alone = ran is True and took == ports and len(ports) == 1 and not ports[0].held
        bus = Port('fleet://', 115200)
        bus.serial = types.SimpleNamespace(console=False, units=(3,))
        with mock.patch.multiple(front, url_transport=lambda _port, _baud: bus):
            ran = Coaxial63100(port='fleet://', unit=3)._load_blank()
    report.check('a waiting node loaded over one transport: its port\'s own, opened once and let go', alone, (ran, len(ports)))
    report.check('and over the bus this process has open: that one, left open', ran is True and took[-1] is bus and bus.held
                 and len(ports) == 2, (ran, len(ports)))


def test_a_blank_node_sends_no_exception(report, node):
    """A blank node's exception is never sent - every blank node on a segment answers at 247 and hears
    another's answer as a request -, one with a unit of its own answers as any server; and the bootloader
    tells its version, in state and in the slot the application reads."""
    from coaxial.comm import protocol
    from coaxial.devices import boot
    from coaxial.devices.boot import Boot
    refusal = protocol.DEVICE | 0x80
    sends = node.lib.boot_h_sends
    report.check('blank at 247: an exception is not sent, an answer is',
                 (sends(bytes([UNIT_BLANK, refusal, 1, 0, 0]), 5), sends(bytes([UNIT_BLANK, protocol.DEVICE, 1]), 3))
                 == (0, 1))
    client = Boot(Wire(node.lib))
    client.hold(SESSION)
    client.assign(UID.hex(), 2, 2)
    report.check('given a unit of its own, an exception is sent as any server sends one',
                 sends(bytes([2, refusal, 1, 0, 0]), 5) == 1)
    slot = ctypes.create_string_buffer(32)
    node.lib.boot_h_hand(slot)
    told = client.state()['boot']
    report.check('the bootloader tells its version: in state, and in the slot the application is handed, '
                 'behind the word that says a bootloader wrote it',
                 told == boot.BOOTLOADER == slot.raw[HAND_BOOT_AT]
                 and struct.unpack_from('<I', slot.raw, HAND_TOLD_AT)[0] == TOLD, (told, slot.raw[HAND_BOOT_AT]))


def test_the_terminals_flag(report, node):
    """The terminal's --image: the answer stated on the command line is the environment's for every open of
    the run, a baseline named among them; a word that is no answer ends the run in the usage."""
    import contextlib
    import io
    import os
    from coaxial.devices import baselines, owning
    from terminal import loader
    kept = os.environ.pop(owning.ANSWER_ENV, None)
    named, said, ended = 'baseline:%s' % baselines.BASELINES[0].name, io.StringIO(), None
    try:
        args = loader._asked(['--image', named])
        stated = os.environ.get(owning.ANSWER_ENV)
        try:
            with contextlib.redirect_stderr(said):
                loader._asked(['--image', 'maybe'])
        except SystemExit as exc:
            ended = exc.code
    finally:
        os.environ.pop(owning.ANSWER_ENV, None)
        if kept is not None:
            os.environ[owning.ANSWER_ENV] = kept
    report.check('--image states the answer for the run, a baseline named', args.image == named == stated, stated)
    report.check('a word that is no answer ends the run in the usage, the answers told',
                 ended == 2 and 'no answer to the image question' in said.getvalue(), said.getvalue()[-160:])


ROSTER = (test_the_hosts_client, test_the_host_loads_its_image, test_a_stopped_load_is_put_back,
          test_the_front_door_owns_the_image, test_a_node_left_blank_is_run_again,
          test_a_bootloader_is_no_absent_board, test_a_waiting_nodes_port_is_opened_once,
          test_a_blank_node_sends_no_exception, test_the_terminals_flag)


if __name__ == '__main__':
    sys.exit(run(ROSTER, 'bootclient'))
