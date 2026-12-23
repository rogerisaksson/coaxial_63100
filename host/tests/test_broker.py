#!/usr/bin/env python3
"""coaxial.comm.broker: one process owns the port, everything else asks it."""
import os
import sys
import threading
import time

from coaxial import errors
from coaxial.comm import broker, broker_client
from tools.dev.job_limit import bounded

#: A TCP port and an address file of its own, so a suite run never fights a
#: broker started at the bench: a shared file pointed the bench's
#: conformance at this suite's broker, on a port it then asked the wrong
#: address to release.
ADDRESS = ('127.0.0.1', 8791)
broker.WHERE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            '.session.addr.test')
#: How long a broker's address file, an attach's answer, a broker's exit and its port given back are waited for by
#: hand, s - in a relay's job what is left of its limit (`job_limit.bounded`).
SERVED_S, ANSWER_S, STOP_S = 4.0, 1.0, 5.0
#: The thread of the broker `served` started last: `stop` waits for its end - the address file it removes as it ends
#: with it, which a broker served next in its place had written already.
LAST = {}


class Report:
    def __init__(self):
        self.passed = self.failed = 0

    def check(self, name, ok, detail=''):
        self.passed += bool(ok)
        self.failed += (not ok)
        print('  %s  %-58s %s' % ('PASS' if ok else 'FAIL', name, detail))


class Fake:

    """A transport that answers without a UART."""

    baud = 115200

    def __init__(self, delay=0.0):
        self.delay = delay
        self.calls = []
        self.inside = 0
        self.overlapped = False
        self.closed = False

    def request(self, unit, function, payload=b'', exact_payload=None,
                timeout=None, reply_shape=None):
        self.inside += 1
        self.overlapped = self.overlapped or self.inside > 1
        try:
            self.calls.append((unit, function, bytes(payload)))
            if self.delay:
                time.sleep(self.delay)
            if function == 0xEE:
                raise errors.ModbusException(unit, function, 4)
            if function == 0xED:
                raise errors.DeviceStateError('the board said no')
            return bytes([unit, function]) + bytes(payload)
        finally:
            self.inside -= 1

    def broadcast(self, function, payload=b'', settle=0.05):
        self.calls.append(('broadcast', function, bytes(payload)))

    def close(self):
        self.closed = True


def served(fake, address=ADDRESS):
    """Run a broker over `fake` in a thread, and hand back a stopper: begun again where its port was still the last
    broker's, a bind refused, SERVED_S by hand at the most - the last broker's thread kept for `stop` (`LAST`)."""
    box, failed = {}, []

    def run():
        # serve() blocks; the server object is reachable through the module
        # only while it lives, so the thread keeps it and the stopper waits.
        try:
            broker.serve('FAKE', 115200, address, transport=fake, linger=0.0)
        except OSError as exc:
            failed.append(exc)

    # Wait on the address file, not on a probe connection: serve() writes it
    # before it answers, and a probe that attached and closed would be the last
    # one out and take the broker down before the test began.
    waited = bounded(SERVED_S)
    until = time.monotonic() + waited          # up in milliseconds
    while True:
        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        while not broker.serving() and thread.is_alive() and time.monotonic() < until:
            time.sleep(0.02)
        if broker.serving():
            break
        if time.monotonic() >= until:
            raise RuntimeError('the broker on %s:%d wrote no address file in the %.0f s waited%s'
                               % (*address, waited, ': %s' % failed[-1] if failed else ''))
        time.sleep(0.05)
    box['thread'] = LAST['thread'] = thread
    return box


def stop(address=ADDRESS):
    """Ask the broker at `address` to give its port back and wait until nothing answers (`broker.stand_down`), STOP_S
    by hand at the most, then clear the address file. A look is not a use, and a broker only looked at stood on through
    200 probes where it lingers 0 s: test_a_client_never_hands_the_line_back's answered the next test's clients, and on
    Linux that test's own broker found its port taken. The broker's thread is waited for to its end, as it removes
    its address file there."""
    gave = broker.stand_down(address, wait=bounded(STOP_S))
    thread = LAST.pop('thread', None)
    if gave and thread is not None:
        thread.join(bounded(STOP_S))
    try:
        os.remove(broker.WHERE)
    except OSError:
        pass


def test_one_client(report):
    """A request crosses unchanged, and the reply comes back as bytes."""
    stop()
    fake = Fake()
    served(fake)
    try:
        client = broker.attach(ADDRESS)
        report.check('a client attaches', client is not None)
        if client is None:
            return

        got = client.request(1, 0x41, b'\x01\x02')
        report.check('the reply crosses intact', got == b'\x01\x41\x01\x02',
                     got.hex(' '))
        report.check('the request crossed unchanged',
                     fake.calls[-1] == (1, 0x41, b'\x01\x02'),
                     str(fake.calls[-1]))
        report.check('the baud comes from the served transport',
                     client.baud == 115200, str(client.baud))
        report.check('and the port it is serving', client.port == 'FAKE',
                     client.port)

        client.broadcast(0x41, b'\x09')
        report.check('a broadcast crosses and answers nothing',
                     fake.calls[-1] == ('broadcast', 0x41, b'\x09'),
                     str(fake.calls[-1]))
        client.close()
        try:
            client.request(1, 0x41, b'')
            said = 'answered'
        except errors.ConnectError as exc:
            said = str(exc)
        report.check('a closed client raises the library\'s error, not the socket\'s',
                     'is closed' in said, said)
    finally:
        stop()


def test_two_sessions(report):
    """Two clients at once, and never inside the transport together."""
    stop()
    fake = Fake(delay=0.004)
    served(fake)
    try:
        clients = [broker.attach(ADDRESS), broker.attach(ADDRESS)]
        report.check('two clients attach at once', all(clients))
        if not all(clients):
            return

        bad = []

        def hammer(client, tag):
            try:
                for _ in range(25):
                    got = client.request(tag, 0x41, bytes([tag]))
                    if got != bytes([tag, 0x41, tag]):
                        bad.append('%d got %s' % (tag, got.hex()))
            except errors.RigError as exc:
                bad.append('%d: %s' % (tag, exc))

        threads = [threading.Thread(target=hammer, args=(c, n + 1))
                   for n, c in enumerate(clients)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()

        report.check('50 requests over two clients, none wrong',
                     not bad, '; '.join(bad[:2]))
        report.check('every reply matched the client that asked',
                     len(fake.calls) == 50, '%d calls' % len(fake.calls))
        # The lock is the whole design: one wire, one slave, and two masters
        # inside a transaction is a frame split between them.
        report.check('never two inside the transport at once',
                     not fake.overlapped)
        told = clients[0].sessions() if clients[0] is not None else []
        report.check('the broker names its sessions, each as it named itself: a load refused under them says '
                     'which to close', told == [broker_client.who()] * 2 and told[0].startswith('pid '), told)
        for client in clients:
            if client is not None:
                client.close()
    finally:
        stop()


def test_errors_cross_as_themselves(report):
    """A refusal arrives as the class it was raised as, with its sentence."""
    stop()
    fake = Fake()
    served(fake)
    try:
        client = broker.attach(ADDRESS)
        if client is None:
            report.check('a client attaches', False)
            return

        try:
            client.request(1, 0xEE)
            raised = None
        except errors.RigError as exc:
            raised = exc
        report.check('a Modbus exception crosses as one',
                     type(raised) is errors.ModbusException,
                     type(raised).__name__)
        # ModbusException formats its message in __init__, so rebuilding from
        # `args` gets `missing 2 required positional arguments` - measured, and
        # it hid a whole run's actual refusal behind a TypeError.
        report.check('with its unit, function and code',
                     getattr(raised, 'code', None) == 4
                     and getattr(raised, 'function', None) == 0xEE,
                     str(raised))

        try:
            client.request(1, 0xED)
            raised = None
        except errors.RigError as exc:
            raised = exc
        report.check('a device refusal crosses as one',
                     type(raised) is errors.DeviceStateError,
                     type(raised).__name__)
        report.check("and carries the board's own sentence",
                     'the board said no' in str(raised), str(raised))
        client.close()
    finally:
        stop()


def test_a_client_never_hands_the_line_back(report):
    """`is_open` is False, so a teardown skips the console handover."""
    stop()
    fake = Fake()
    served(fake)
    try:
        client = broker.attach(ADDRESS)
        if client is None:
            report.check('a client attaches', False)
            return
        report.check('is_open is False on a broker client',
                     client.is_open is False)
        client.close()
        report.check('closing a client leaves the served transport open',
                     not fake.closed)
    finally:
        stop()


def test_a_stale_address_is_not_a_broker(report):
    """The file outlives a killed process, and reads like a live one."""
    import json

    stop()
    report.check('nothing serving reads as nothing', broker.serving() is None)

    with open(broker.WHERE, 'w', encoding='utf-8') as handle:
        json.dump({'serial': 'COM99', 'pid': 1, 'kind': 'probe',
                   'host': '127.0.0.1', 'tcp': 8792}, handle)
    try:
        report.check('a stale file still names a broker',
                     (broker.serving() or {}).get('serial') == 'COM99')
        report.check('but attaching to it answers None',
                     broker.attach(('127.0.0.1', 8792), timeout=0.5) is None)

        # The hole this closes: `auto` saw the file, committed to a real port,
        # and raised instead of falling back.
        from coaxial.comm.session import answers
        report.check('and the session layer says it does not answer',
                     answers({'host': '127.0.0.1', 'tcp': 8792}) is False)
    finally:
        stop()

    # The other half: a broker that is there answers, and asking does not count
    # as a use - the question must not be what takes it down.
    fake = Fake()
    served(fake)
    try:
        from coaxial.comm.session import answers as asks
        report.check('a live broker answers that question',
                     asks({'host': ADDRESS[0], 'tcp': ADDRESS[1]}) is True)
        waited = bounded(ANSWER_S)
        attached = broker.attach(ADDRESS, timeout=waited)
        try:
            report.check('and asking did not take it down', attached is not None,
                         '' if attached is not None else 'no answer in the %.0f s waited' % waited)
        finally:
            if attached is not None:
                attached.close()
    finally:
        stop()


def test_frame_length(report):
    """The reply shapes that stop a read on its last byte."""
    from machine.rig.rtu import crc16
    from coaxial.comm.transport import ACK, frame_length

    def framed(payload, unit=1, fc=0x6E):
        body = bytes([unit, fc]) + payload
        return body + crc16(body).to_bytes(2, 'little')

    took = framed(b'\x01')
    report.check('an ack: took=1 is five bytes, known from the third',
                 frame_length(ACK, took[:3]) == 5 == len(took))
    refusal = framed(b'\x00\x05hands')
    report.check('a refusal: the length-prefixed reason is counted in',
                 frame_length(ACK, refusal[:4]) == len(refusal))
    report.check('and neither is knowable before its deciding byte',
                 frame_length(ACK, took[:2]) == 0
                 and frame_length(ACK, refusal[:3]) == 0)
    exc = framed(b'\x03', fc=0x6E | 0x80)[:5]
    report.check('an exception frame is five bytes under ANY shape',
                 frame_length(ACK, exc[:2]) == 5
                 and frame_length({'at': 0, 'head': 1, 'stride': 55}, exc[:2]) == 5)
    counted = framed(bytes([2]) + b'x' * 110)
    shape = {'at': 0, 'head': 1, 'stride': 55}
    report.check('a counted reply is head + count x stride',
                 frame_length(shape, counted[:3]) == len(counted))
    report.check('no shape means read until quiet',
                 frame_length(None, took) == 0)


def test_ack_skips_the_quiet_time(report):
    """The ACK shape through the real read loop, on a scripted port."""
    import types

    from coaxial.comm import transport as tmod
    from machine.rig.rtu import crc16

    class _StubSerial:
        """A slave in four methods: the scripted `reply` arrives when
        the request is written - preloading the stream instead met
        transmit()'s purge-on-unclean and tested an empty wire."""

        def __init__(self, *args, **kwargs):
            self.stream = b''
            self.reply = b''
            self.hungry = 0            # reads and looks that found nothing

        @property
        def in_waiting(self):
            if not self.stream:
                self.hungry += 1       # the quiet wait looks here (transport._arrives)
            return len(self.stream)

        def read(self, n=1):
            if not self.stream:
                self.hungry += 1
                return b''
            got, self.stream = self.stream[:n], self.stream[n:]
            return got

        def write(self, data):
            self.stream = self.reply
            return len(data)

        def flush(self):
            pass

        def reset_input_buffer(self):
            self.stream = b''

    def framed(payload, fc=0x6E):
        body = bytes([1, fc]) + payload
        return body + crc16(body).to_bytes(2, 'little')

    real = tmod.serial
    tmod.serial = types.SimpleNamespace(Serial=_StubSerial, serial_for_url=_StubSerial,
                                        SerialException=Exception)
    try:
        port = tmod.Transport('STUB', 115200)
        port.serial.reply = framed(b'\x01')
        got = port.request(1, 0x6E, b'', reply_shape=tmod.ACK)
        report.check('a shaped ack returns its payload', got == b'\x01', got)
        report.check('without one hungry look - no quiet time paid',
                     port.serial.hungry == 0, port.serial.hungry)

        port.serial.reply = framed(b'\x01')
        got = port.request(1, 0x6E, b'')
        report.check('the same frame unshaped still decodes', got == b'\x01')
        report.check('but pays the quiet wait, which is what the shape buys',
                     port.serial.hungry >= 1, port.serial.hungry)

        port.serial.hungry = 0
        port.serial.reply = framed(b'\x00\x05hands')
        got = port.request(1, 0x6E, b'', reply_shape=tmod.ACK)
        report.check('a shaped refusal arrives whole, still without a wait',
                     got == b'\x00\x05hands' and port.serial.hungry == 0,
                     (got, port.serial.hungry))
    finally:
        tmod.serial = real


def test_a_broadcast_waits_out_its_frame(report):
    """Frames with no reply between them leave t3.5 on the wire, not at the write: a probe's
    port returns from the write with the frame still to shift out."""
    import time
    import types

    from coaxial.comm import transport as tmod

    class _Line:
        """A port that takes a frame whole and says when."""

        def __init__(self, *args, **kwargs):
            self.written = []
            self.in_waiting = 0

        def write(self, data):
            self.written.append((time.perf_counter(), len(data)))
            return len(data)

        def read(self, n=1):
            return b''

        def flush(self):
            pass

        def reset_input_buffer(self):
            pass

    real = tmod.serial
    tmod.serial = types.SimpleNamespace(Serial=_Line, serial_for_url=_Line,
                                        SerialException=Exception)
    try:
        port = tmod.Transport('STUB', 115200)
        for _chunk in range(3):
            port.broadcast(0x6E, bytes(228), settle=0.002)
        try:
            port.request(1, 0x6E, b'', timeout=0.0)
        except tmod.NoReplyError:
            pass
        sent = port.serial.written
        least = min(b[0] - a[0] for a, b in zip(sent, sent[1:]))
        owed = sent[0][1] * tmod.CHAR_BITS / 115200 + port.interframe_gap
        report.check('a chunk, 232 B at 115 200, is 20.1 ms on the wire', sent[0][1] == 232
                     and abs(port.on_wire(232) - 0.0201389) < 1e-6, sent[0])
        report.check('each next frame starts t3.5 after the last one left the wire',
                     least >= owed, '%.1f ms of %.1f' % (1e3 * least, 1e3 * owed))
    finally:
        tmod.serial = real


def test_cleanup_closes_sockets(report):
    """BrokerTransport.close closes the socket even if _file fails; stand_down closes probes."""
    closed = []

    class BadFile:
        def close(self):
            raise OSError('broken file')

    class FakeSock:
        def close(self):
            closed.append('sock')

    bt = broker.BrokerTransport.__new__(broker.BrokerTransport)
    setattr(bt, '_file', BadFile())
    setattr(bt, '_sock', FakeSock())
    bt.close()
    report.check('BrokerTransport.close closes _sock even when _file.close raises',
                 closed == ['sock'], closed)

    probes = []

    class Probe:
        def __init__(self):
            self.closed = False

        def stand_down(self):
            return None

        def close(self):
            self.closed = True

    calls = [0]
    real_attach = broker.attach

    def fake_attach(address=(broker.HOST, broker.PORT), timeout=10.0):
        calls[0] += 1
        if calls[0] <= 3:
            p = Probe()
            probes.append(p)
            return p
        return None

    broker.attach = fake_attach
    waited = bounded(ANSWER_S)
    try:
        ok = broker.stand_down(address=(broker.HOST, broker.PORT), wait=waited)
    finally:
        broker.attach = real_attach
    report.check('stand_down closes every probe socket while waiting for broker exit',
                 ok and len(probes) == 3 and all(p.closed for p in probes),
                 (ok, [p.closed for p in probes], 'the exit waited %.0f s' % waited))

    import socket
    created = []
    real_conn = socket.create_connection

    def tracked_conn(*a, **kw):
        s = real_conn(*a, **kw)
        created.append(s)
        return s

    srv = socket.create_server(('127.0.0.1', 0))
    port = srv.getsockname()[1]

    def drop_peer():
        try:
            conn, _ = srv.accept()
            conn.close()
        except OSError:
            pass

    t = threading.Thread(target=drop_peer, daemon=True)
    t.start()
    broker.socket.create_connection = tracked_conn
    failed = False
    try:
        try:
            broker.BrokerTransport(('127.0.0.1', port), timeout=1.0)
        except (errors.RigError, OSError):
            failed = True
    finally:
        broker.socket.create_connection = real_conn
        srv.close()
        t.join(timeout=1.0)
    report.check('BrokerTransport.__init__ closes socket on handshake failure',
                 failed and len(created) == 1 and created[0].fileno() == -1,
                 (failed, [s.fileno() for s in created]))


def main():
    report = Report()
    for test in (test_one_client, test_two_sessions,
                 test_errors_cross_as_themselves,
                 test_a_client_never_hands_the_line_back,
                 test_a_stale_address_is_not_a_broker, test_frame_length,
                 test_ack_skips_the_quiet_time,
                 test_a_broadcast_waits_out_its_frame,
                 test_cleanup_closes_sockets):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
