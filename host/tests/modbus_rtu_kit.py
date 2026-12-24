"""Harness wrapper, RTU framing and request-length oracle checks for test_modbus_core."""
import ctypes
import os

HERE = os.path.dirname(os.path.abspath(__file__))
HOST = os.path.dirname(HERE)
REPO = os.path.dirname(HOST)


class Core:
    """One harness instance: a slave, its bank, and an RTU transport."""

    def __init__(self, lib):
        self.lib = lib
        lib.mbh_new.restype = ctypes.c_void_p
        self.h = ctypes.c_void_p(lib.mbh_new())

    def close(self):
        self.lib.mbh_free(self.h)

    def execute(self, req, cap=253):
        buf = (ctypes.c_ubyte * max(cap, 1))()
        n = self.lib.mbh_execute(self.h, bytes(req), ctypes.c_size_t(len(req)),
                                 buf, ctypes.c_size_t(cap))
        return bytes(buf[:n])

    def exception(self, req, cap=253):
        """(fc, code) for an exception reply, or (None, None) for anything else."""
        rsp = self.execute(req, cap)
        if len(rsp) == 2 and rsp[0] & 0x80:
            return rsp[0] & 0x7F, rsp[1]
        return None, None

    # -- the model's own switches ----------------------------------------
    def drop(self, which):
        self.lib.mbh_drop(self.h, ctypes.c_int(which))

    def accept_all(self, on=1):
        self.lib.mbh_accept_all(self.h, ctypes.c_int(on))

    def fail_write_at(self, addr):
        self.lib.mbh_fail_write_at(self.h, ctypes.c_int(addr))

    def bad_value(self, value):
        self.lib.mbh_bad_value(self.h, ctypes.c_int(value))

    def set_id(self, text):
        self.lib.mbh_set_id(self.h, text.encode())

    def hold(self, addr):
        self.lib.mbh_hold.restype = ctypes.c_uint16
        return self.lib.mbh_hold(self.h, ctypes.c_uint16(addr))

    def coil(self, addr):
        self.lib.mbh_coil.restype = ctypes.c_ubyte
        return self.lib.mbh_coil(self.h, ctypes.c_uint16(addr))

    # -- the transport ----------------------------------------------------
    def rtu_init(self, unit=1, baud=115200, bits=11, ticks_per_us=475):
        self.lib.mbh_rtu_init(self.h, ctypes.c_ubyte(unit), ctypes.c_uint32(baud),
                              ctypes.c_ubyte(bits), ctypes.c_uint32(ticks_per_us))

    def byte(self, b, ticks):
        self.lib.mbh_rtu_byte(self.h, ctypes.c_ubyte(b), ctypes.c_uint32(ticks))

    def rtu_error(self, ticks):
        self.lib.mbh_rtu_error(self.h, ctypes.c_uint32(ticks))

    def busy(self):
        return bool(self.lib.mbh_rtu_busy(self.h))

    def t35(self):
        self.lib.mbh_rtu_t35.restype = ctypes.c_uint32
        return self.lib.mbh_rtu_t35(self.h)

    def t15(self):
        self.lib.mbh_rtu_t15.restype = ctypes.c_uint32
        return self.lib.mbh_rtu_t15(self.h)

    def service(self, ticks):
        buf = (ctypes.c_ubyte * 256)()
        n = self.lib.mbh_rtu_service(self.h, ctypes.c_uint32(ticks), buf,
                                     ctypes.c_size_t(256))
        return bytes(buf[:n])

    def hint(self, on):
        self.lib.mbh_rtu_hint(self.h, ctypes.c_int(1 if on else 0))

    def shared(self, on):
        self.lib.mbh_rtu_shared(self.h, ctypes.c_int(1 if on else 0))

    def counters(self):
        six = (ctypes.c_uint32 * 6)()
        self.lib.mbh_rtu_counters(self.h, six)
        return dict(zip(('bus_message', 'bus_comm_error', 'server_message',
                         'server_exception', 'server_no_response',
                         'char_overrun'), list(six)))

    def feed(self, frame, start=1000000, step=100):
        """A whole frame at line rate; returns the last character's tick."""
        for i, b in enumerate(frame):
            self.byte(b, (start + i * step) & 0xFFFFFFFF)
        return (start + (len(frame) - 1) * step) & 0xFFFFFFFF

    def crc(self, data):
        self.lib.mbh_crc16.restype = ctypes.c_uint16
        return self.lib.mbh_crc16(bytes(data), ctypes.c_size_t(len(data)))

    def adu(self, unit, pdu):
        body = bytes([unit]) + bytes(pdu)
        return body + self.crc(body).to_bytes(2, 'little')


def test_rtu_frame(report, lib):
    """A frame ends when the line has been quiet for t3.5, and only then."""
    core = Core(lib)
    core.rtu_init()
    frame = core.adu(1, b'\x03\x00\x00\x00\x02')

    at = core.feed(frame)
    report.check('a frame in progress reports busy', core.busy())
    report.check('and is not delivered before t3.5 of silence',
                 core.service(at + core.t35() - 1) == b'', 'still framing')

    rsp = core.service(at + core.t35() + 1)
    report.check('after t3.5 the response comes back addressed to this unit',
                 len(rsp) > 4 and rsp[0] == 1 and rsp[1] == 3, rsp.hex(' '))
    report.check('and it carries a CRC that checks out',
                 lib.mbh_crc_check(rsp, ctypes.c_size_t(len(rsp))) != 0)
    report.check('the transport is idle again', not core.busy())

    counters = core.counters()
    report.check('one bus message, one server message, no errors',
                 counters['bus_message'] == 1 and
                 counters['server_message'] == 1 and
                 counters['bus_comm_error'] == 0, str(counters))
    core.close()


def test_rtu_gap(report, lib):
    """A gap longer than t1.5 inside a frame means it was never a frame."""
    core = Core(lib)
    core.rtu_init()
    frame = core.adu(1, b'\x03\x00\x00\x00\x02')

    for i, b in enumerate(frame[:3]):
        core.byte(b, 1000000 + i * 100)
    late = 1000000 + 3 * 100 + core.t15() + 10
    for i, b in enumerate(frame[3:]):
        core.byte(b, late + i * 100)

    report.check('a frame with a t1.5 gap in it produces no response',
                 core.service(late + len(frame) * 100 + core.t35() + 1) == b'')
    counters = core.counters()
    report.check('and is counted as a bus communication error',
                 counters['bus_comm_error'] == 1 and counters['bus_message'] == 1,
                 str(counters))
    core.close()


def test_rtu_wrap(report, lib):
    """The tick counter wraps at exactly 2^32, and the arithmetic must hold."""
    core = Core(lib)
    core.rtu_init()
    frame = core.adu(1, b'\x03\x00\x00\x00\x01')

    start = (1 << 32) - (len(frame) * 100) // 2
    at = core.feed(frame, start=start)
    report.check('the frame straddles the wrap', at < start, 'ticks %d -> %d'
                 % (start, at))
    report.check('nothing is delivered before t3.5, across the wrap',
                 core.service((at + core.t35() - 1) & 0xFFFFFFFF) == b'')
    rsp = core.service((at + core.t35() + 1) & 0xFFFFFFFF)
    report.check('and the response arrives once t3.5 has really elapsed',
                 len(rsp) > 4 and rsp[1] == 3, rsp.hex(' '))
    core.close()


def test_rtu_addressing(report, lib):
    """Whose frame it is, and the two ways that answer changes the reply."""
    core = Core(lib)
    core.rtu_init(unit=1)

    other = core.adu(9, b'\x03\x00\x00\x00\x01')
    at = core.feed(other)
    report.check("a frame for another unit gets no response",
                 core.service(at + core.t35() + 1) == b'')
    counters = core.counters()
    report.check('and is not counted against this server',
                 counters['server_message'] == 0 and counters['bus_message'] == 1,
                 str(counters))

    cast = core.adu(0, b'\x06\x00\x07\x12\x34')
    at = core.feed(cast, start=at + core.t35() + 1000)
    report.check('a broadcast is never answered',
                 core.service(at + core.t35() + 1) == b'')
    report.check('but it was executed', core.hold(7) == 0x1234,
                 hex(core.hold(7)))
    counters = core.counters()
    report.check('and counted as a frame handled with no reply',
                 counters['server_no_response'] == 1, str(counters))
    core.close()


def _written(at, words):
    """FC16 of `words` registers from `at`, each 1."""
    return b'\x10' + at.to_bytes(2, 'big') + words.to_bytes(2, 'big') + bytes((2 * words,)) + b'\x00\x01' * words


def test_rtu_shared(report, lib):
    """What a broadcast may ask of every board at once (`cmd_request_shared`, the application's rule): the joints' banks
    and the clock's latch. Every other request, each device's every operation and each register's write, is one
    board's: neither executed nor answered nor counted its own, where a server without the rule takes it."""
    from coaxial.comm import protocol
    lib.mbh_request_shared.restype = ctypes.c_int

    def may(pdu):
        return bool(lib.mbh_request_shared(bytes(pdu), ctypes.c_uint16(len(pdu))))
    banks = [r for r in range(0x10000) if 0x0100 <= r < 0x0200 or 0x0240 <= r < 0x0280]
    ops = [(d, o) for d in range(256) for o in range(256) if may((0x6E, d, o)) or may((0x6E, d, o) + (0,) * 16)]
    report.check("of the device operations a broadcast may ask the clock's latch alone, with and without a payload",
                 ops == [(protocol.DEVICE_TIME, protocol.TimeOp.LATCH)], ops[:6])
    ones = [at for at in range(0x10000) if may(_written(at, 1))]
    report.check("of the registers' writes the joints' banks alone", ones == banks, '%d of %d' % (len(ones), len(banks)))
    report.check('a write that leaves the banks, at either end, is none; one over the four of a pass is',
                 may(_written(0x0100, 120)) and may(_written(0x01C0, 64)) and may(_written(0x0240, 64))
                 and not any(may(_written(at, n)) for at, n in ((0x00FF, 2), (0x01C1, 64), (0x01FF, 2), (0x023F, 2), (0x0241, 64))))
    other = [bytes((fc,)) + tail for fc in range(256) if fc not in (0x10, 0x6E)
             for tail in (b'', b'\x01\x00', b'\x01\x00\x00\x01', b'\x01\x00\x00\x01\x02\x00\x01')]
    cut = [_written(0x0100, 2)[:n] for n in range(6)] + [bytes((protocol.DEVICE, protocol.DEVICE_TIME)), b'\x6e', b'']
    report.check('no other function, and none cut short', not any(may(pdu) for pdu in other + cut), '%d asked' % len(other + cut))
    # The unit id written, the gate armed and a bank's word: on the wire, with the rule and without.
    took = {}
    for ruled in (False, True):
        core = Core(lib)
        core.rtu_init(unit=1)
        core.shared(ruled)
        at, seen = 0, []
        for pdu in (b'\x06\x00\x07\x12\x34', b'\x06\x03\x00\x00\x01', _written(0x0100, 2)):
            at = core.feed(core.adu(0, pdu), start=at + core.t35() + 1000)
            before = core.counters()['server_message']
            silent = core.service(at + core.t35() + 1) == b''
            seen.append((silent, core.counters()['server_message'] - before))
        took[ruled] = seen, core.hold(7)
        core.close()
    report.check('a broadcast the rule refuses is not executed, not answered and not counted; one it lets by is served',
                 took[True] == ([(True, 0), (True, 0), (True, 1)], 0x1007)
                 and took[False] == ([(True, 1)] * 3, 0x1234), took)


def test_rtu_rejects(report, lib):
    """Bad CRC, a runt, an over-long ADU and a receiver error."""
    core = Core(lib)
    core.rtu_init()

    frame = bytearray(core.adu(1, b'\x03\x00\x00\x00\x01'))
    frame[-1] ^= 0xFF
    at = core.feed(bytes(frame))
    report.check('a bad CRC is answered with silence, never an exception',
                 core.service(at + core.t35() + 1) == b'')
    report.check('and counted as a communication error',
                 core.counters()['bus_comm_error'] == 1,
                 str(core.counters()))

    at = core.feed(b'\x01\x03', start=at + core.t35() + 1000)
    report.check('a frame shorter than the smallest legal ADU is discarded',
                 core.service(at + core.t35() + 1) == b'')

    long_frame = bytes([1]) + bytes(300)
    at = core.feed(long_frame, start=at + core.t35() + 1000)
    report.check('an ADU longer than 256 bytes is discarded, not truncated',
                 core.service(at + core.t35() + 1) == b'')

    core.rtu_error(at + core.t35() + 2000)
    at = core.feed(core.adu(1, b'\x03\x00\x00\x00\x01'),
                   start=at + core.t35() + 2100)
    report.check('a receiver error discards the frame it interrupted',
                 core.service(at + core.t35() + 1) == b'')
    report.check('and is counted as a character overrun',
                 core.counters()['char_overrun'] == 1, str(core.counters()))
    core.close()


def test_rtu_exception(report, lib):
    """An exception is a reply like any other, and is counted as one."""
    core = Core(lib)
    core.rtu_init()
    at = core.feed(core.adu(1, b'\x03\x00\x00\x00\x00'))     # qty 0
    rsp = core.service(at + core.t35() + 1)
    report.check('an illegal quantity comes back as an exception frame',
                 len(rsp) == 5 and rsp[1] == 0x83 and rsp[2] == 3,
                 rsp.hex(' '))
    report.check('counted in server_exception',
                 core.counters()['server_exception'] == 1,
                 str(core.counters()))
    core.close()


def test_rtu_early_dispatch(report, lib):
    """A proven request is delivered on its own CRC, not after t3.5."""
    h = Core(lib)
    h.rtu_init()
    h.hint(True)

    # FC 0x03, a fixed five-byte PDU the host-built oracle proves.
    frame = h.adu(1, [0x03, 0x00, 0x00, 0x00, 0x01])
    last = h.feed(frame)
    reply = h.service(last)
    report.check('a proven frame is served the tick its last byte lands',
                 len(reply) > 0 and reply[1] == 0x03, reply.hex(' '))
    report.check('and the transport is idle again, mid-silence',
                 not h.busy(), h.busy())

    # The same frame with its CRC broken: the early path must not consume it;
    # the t3.5 judge sees the same bytes and counts the error.
    bad = frame[:-2] + bytes([frame[-2] ^ 0xFF, frame[-1]])
    last = h.feed(bad)
    early = h.service(last)
    before = h.counters()['bus_comm_error']
    late = h.service((last + h.t35() + 1) & 0xFFFFFFFF)
    after = h.counters()['bus_comm_error']
    report.check('a broken CRC is never taken early',
                 early == b'' and late == b'', (early + late).hex(' '))
    report.check('and the silence-path judges it, once',
                 after == before + 1, '%d -> %d' % (before, after))

    # An unproven shape - FC 0x42's optional tail - waits the silence out even
    # though its CRC is fine.
    frame = h.adu(1, [0x42])
    last = h.feed(frame)
    report.check('an unproven shape still waits out t3.5',
                 h.service(last) == b'' and h.busy(), h.busy())
    h.service((last + h.t35() + 1) & 0xFFFFFFFF)

    # Another unit's request, and its answer, are closed on their proven shapes unserved: the next frame
    # on the bus is heard at once, not after t3.5 (a bus polled round-robin).
    served = h.counters()['server_message']
    frame = h.adu(9, [0x03, 0x00, 0x00, 0x00, 0x01])
    last = h.feed(frame)
    report.check("another node's request is closed on its shape, unserved",
                 h.service(last) == b'' and not h.busy()
                 and h.counters()['server_message'] == served, h.busy())
    frame = h.adu(9, [0x03, 0x02, 0x12, 0x34])
    last = h.feed(frame)
    report.check("and that node's answer too",
                 h.service(last) == b'' and not h.busy(), h.busy())
    frame = h.adu(9, [0x17, 0x02, 0x00, 0x00, 0x01, 0x04, 0x00, 0x00, 0x01, 0x02, 0x00, 0x07])
    last = h.feed(frame)
    turned = h.service(last) == b'' and not h.busy()
    frame = h.adu(9, [0x17, 0x02, 0x00, 0x2A])
    last = h.feed(frame)
    report.check("another node's turn (FC23) is closed on its shape, request and answer",
                 turned and h.service(last) == b'' and not h.busy(), h.busy())
    frame = h.adu(1, [0x03, 0x00, 0x00, 0x00, 0x01])
    last = h.feed(frame, start=(last + h.t15()) & 0xFFFFFFFF)
    reply = h.service(last)
    report.check('a request for this node right behind them is served the tick it lands',
                 len(reply) > 0 and reply[0] == 1 and reply[1] == 0x03, reply.hex(' '))
    # Another node's custom answer is its own shape: it waits the silence out.
    frame = h.adu(9, [0x42, 0x01])
    last = h.feed(frame)
    report.check("another node's unproven shape still waits out t3.5",
                 h.service(last) == b'' and h.busy(), h.busy())
    h.service((last + h.t35() + 1) & 0xFFFFFFFF)

    # With no oracle installed every frame waits t3.5.
    h.hint(False)
    frame = h.adu(1, [0x03, 0x00, 0x00, 0x00, 0x01])
    last = h.feed(frame)
    report.check('without the oracle every frame waits, as it always did',
                 h.service(last) == b'' and h.busy(), h.busy())
    h.close()


def test_oracle_prefixes(report, lib):
    """The C oracle and the Python mirror, over every prefix of every hinted
    shape - and over the shapes that must never prove.
    """
    from coaxial.comm.protocol import request_length as mirror

    fn = lib.mbh_request_length
    fn.restype = ctypes.c_uint16

    def oracle(pdu, have):
        return fn(bytes(pdu), ctypes.c_uint16(have))

    # Real request PDUs, encoded exactly as the host classes send them.
    proven = [
        bytes([0x03, 0x00, 0x10, 0x00, 0x02]),            # FC03 read
        bytes([0x06, 0x00, 0x01, 0x00, 0x01]),            # FC06 write
        bytes([0x6E, 3, 1, 45, 0, 1, 0xC2, 0x00]),        # cal set_param
        bytes([0x6E, 4, 2, 0, 100, 0, 0, 0, 0,
               0, 0, 1, 0xF4]),                           # duty + periods
        bytes([0x6E, 6, 4, 15]),                          # daq read, want
        bytes([0x6E, 6, 0]),                              # daq state
        bytes([0x6E, 7, 0]),                              # clock latch
        bytes([0x6E, 10, 1, 3]),                          # drive mode
        bytes([0x6E, 10, 2, 1, 0, 0, 0x03, 0xE8]),        # drive setpoint
        bytes([0x6E, 10, 4, 0, 0x0F, 0x42, 0x40]),        # drive theta
    ]
    never = [
        bytes([0x6E, 4, 2, 0, 100, 0, 0, 0, 0]),          # duty, short form
        bytes([0x6E, 6, 4]),                              # daq read, no want
        bytes([0x42, 3]),                                 # adc table, paged
        bytes([0x6E, 5, 2, 4]),                           # ring take: unhinted
    ]

    bad = []
    for pdu in proven + never:
        full = len(pdu)
        expect_full = full if pdu in proven else 0
        for have in range(1, full + 1):
            c = oracle(pdu[:have], have)
            m = mirror(pdu[:have], have)
            if c != m:
                bad.append('%s@%d: C %d mirror %d'
                           % (pdu.hex(), have, c, m))
            # A shape may name its full length before the tail arrives (the
            # early path fires only once the bytes are all in hand), so the
            # forbidden answers are a length at or under `have` that is not
            # the true end, and at the end, anything but the truth.
            if c != 0:
                if c < have or (have == full and c != expect_full
                                and expect_full != 0):
                    bad.append('%s@%d fires wrong: %d'
                               % (pdu.hex(), have, c))
                if expect_full == 0 and c == have:
                    bad.append('%s@%d proves a never-shape'
                               % (pdu.hex(), have))
    report.check('the C oracle and the mirror agree on every prefix',
                 not bad, '; '.join(bad[:3]))


def test_fixed_dict_matches_tables(report, lib):
    """The mirror's non-0x6E lengths against the dispatch tables' own
    req_len rows, read out of the C source - the same binding
    test_simulated uses on s_adcTable.
    """
    import io
    import re
    from coaxial.comm.protocol import request_length as mirror

    rows = {}
    names = {}
    with io.open(os.path.join(REPO, 'comms', 'inc', 'cmd.h'), encoding='utf-8') as f:
        for line in f:
            m = re.match(r'#define (CMD_\w+)\s+(0x[0-9A-Fa-f]+)U', line)
            if m:
                names[m.group(1)] = int(m.group(2), 16)
    for fname in ('cmd_board.c', 'cmd_test.c'):
        with io.open(os.path.join(REPO, 'comms', 'src', fname), encoding='utf-8') as f:
            for line in f:
                m = re.match(r'\s*\{ (CMD_\w+),\s*"[^"]+",\s*'
                             r'(CMD_LEN_VARIABLE|\d+)U?,', line)
                if m and m.group(1) in names:
                    code = names[m.group(1)]
                    rows[code] = (None if m.group(2) == 'CMD_LEN_VARIABLE'
                                  else int(m.group(2)))

    bad = []
    for code, req_len in sorted(rows.items()):
        if code == 0x6E:
            continue
        probe = bytes([code]) + bytes(9)
        got = mirror(probe, len(probe))
        want = 0 if req_len is None else 1 + req_len
        if got != want:
            bad.append('0x%02X: mirror %d, table %s' % (code, got, want))
    report.check('the mirror matches the dispatch tables row for row',
                 len(rows) >= 15 and not bad,
                 '; '.join(bad[:3]) or '%d rows' % len(rows))
