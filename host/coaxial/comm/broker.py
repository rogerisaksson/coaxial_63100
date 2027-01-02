"""One process owns the serial port; everything else asks it."""
import json
import os
import socket
import socketserver
import subprocess
import sys
import threading
import time
from contextlib import suppress
from typing import Any, cast

from coaxial import errors
from coaxial.acquire.fanout import Fanout
from coaxial.comm import ports, protocol
from coaxial.comm.broker_client import (
    CONNECT_S, HOST, PORT, BrokerTransport, line, UNNAMED)
from coaxial.comm.transport import Transport, hand_to_binary
from coaxial.errors import NoReplyError, RigError
from machine.rig import links

#: Where the broker says what it is serving, so a client can name the port it
#: ended up on rather than guessing. Beside the session snapshot, and removed
#: on the way out.
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # host/
WHERE = os.path.join(ROOT, 'tools', '.session.addr')
#: The script that serves a port, in host/tools/target.
SERVED_BY = 'session.py'
#: Between two drains of a board that had nothing, s.
IDLE_S = 0.002
#: Between two looks at a broker that comes up or goes down, and before a board that gave no reply is asked again, s.
LOOK_S = 0.05


class _Handler(socketserver.StreamRequestHandler):
    """One client, one line at a time, every wire op under the server's lock."""

    @property
    def served(self) -> '_Server':
        """The broker's own server, which socketserver hands its handler as its base kind."""
        return cast('_Server', self.server)

    def setup(self):
        socketserver.StreamRequestHandler.setup(self)
        #: What the client says it is (`broker_client.who`), told with each line.
        self.who = None

    def finish(self):
        # The count comes down first.
        try:
            last = self._release()
        finally:
            with suppress(OSError):
                socketserver.StreamRequestHandler.finish(self)
        # The last session takes it down, after `linger`.
        if last and self.served.until_idle:
            threading.Thread(target=_stand_down_when_idle, args=(self.served,),
                             daemon=True).start()

    def _release(self):
        """Give up this client's use, if it had one. True if it was the last."""
        users = self.served.users
        with self.served.lock:
            used = self in users
            users.discard(self)
            return used and not users

    def handle(self):
        while True:
            raw = self.rfile.readline()
            if not raw:
                return
            try:
                message = json.loads(raw.decode('utf-8'))
            except ValueError:
                message = None
            if not isinstance(message, dict):
                answer = {'error': 'RigError', 'message': 'not a request'}
            else:
                answer = self._answer(message)
            self.wfile.write(line(answer))
            self.wfile.flush()

    def _answer(self, message):
        served = self.served
        op = message.get('op')
        self.who = message.get('who') or self.who
        # A look is not a use.
        if op in ('request', 'broadcast', 'daq_stream', 'daq_take') and self not in served.users:
            with served.lock:
                served.users.add(self)
                served.ever_used = True
        try:
            return self._do(served, op, message)
        except errors.RigError as exc:
            # The class name and its arguments, so the client raises what it
            # would have raised in-process.
            return {'error': type(exc).__name__, 'message': str(exc),
                    'fields': {k: v for k, v in vars(exc).items()
                               if isinstance(v, (int, str))}}
        except Exception as exc:
            # The server's edge: whatever a request raised goes back to the
            # client in words, and the broker keeps serving.
            return {'error': 'RigError',
                    'message': '%s: %s' % (type(exc).__name__, exc)}

    @staticmethod
    def _do(served, op, message):
        """One op, by the table below - an op it does not list is refused in
        words, as everything else here is.
        """
        handler = OPS.get(op)
        if handler is None:
            return {'error': 'RigError', 'message': 'unknown op %r' % (op,)}
        return handler(served, message)


def _baud(served, message):
    return {'baud': served.transport.baud}


def _port(served, message):
    return {'port': served.serial_port}


def _clients(served, message):
    return {'clients': served.clients}


def _sessions(served, message):
    """Who uses the port, as each named itself: a refusal to load under them says which to close."""
    with served.lock:
        return {'sessions': sorted(user.who or UNNAMED for user in served.users)}


def _answers(served, message):
    """A look, not a use: the staleness check asks this before it commits
    `auto` to a real port, and whoever asks whether the board is there
    must not become the last one out.
    """
    unit = int(message.get('unit', 1))
    try:
        with served.lock:
            served.transport.request(
                unit, protocol.VERSION, b'', None, 1.0)
            served.last_unit = unit
    except (errors.RigError, OSError):
        return {'answers': False}
    served.spoke()
    return {'answers': True}


def _stand_down(served, message):
    """Only with nobody using it."""
    with served.lock:
        busy = served.clients
    if busy:
        return {'error': 'DeviceStateError',
                'message': '%d session%s still using %s'
                           % (busy, '' if busy == 1 else 's',
                              served.serial_port)}
    threading.Thread(target=served.shutdown, daemon=True).start()
    return {'payload': ''}


def _request(served, message):
    unit = int(message['unit'])
    with served.lock:
        served.last_unit = unit
        got = served.retrying(
            unit, message['function'],
            bytes.fromhex(message['payload']),
            message['exact_payload'], message['timeout'],
            message.get('reply_shape'))
    served.spoke()
    return {'payload': bytes(got).hex()}


def _daq_stream(served, message):
    unit = int(message.get('unit') or 1)
    served.last_unit = unit
    served.stream(int(message['stride']), int(message['records']), unit)
    return served.fanout.state()


def _daq_unstream(served, message):
    served.unstream()
    return {'streaming': False}


def _daq_state(served, message):
    if served.fanout is None:
        return {'streaming': False}
    got = served.fanout.state()
    got['streaming'] = served.streaming
    return got


def _daq_take(served, message):
    if served.fanout is None:
        raise errors.RigError(
            'nothing is streaming - daq_stream first, and the '
            'broker will keep the ring for every client on it')
    blob, first, lost, nxt = served.fanout.take(
        int(message['from']), int(message.get('max') or 0))
    return {'blob': blob.hex(), 'first': first, 'lost': lost, 'next': nxt}


def _broadcast(served, message):
    with served.lock:
        served.transport.broadcast(
            message['function'], bytes.fromhex(message['payload']),
            message['settle'])
    served.spoke()
    return {'payload': ''}


#: What a client may ask of the broker, by the `op` in its line: each a
#: function of the server and the message, answering a dict the client
#: reads back as the reply or the raise.
OPS = {
    'baud': _baud, 'port': _port, 'clients': _clients, 'sessions': _sessions, 'answers': _answers,
    'stand_down': _stand_down, 'request': _request, 'broadcast': _broadcast,
    'daq_stream': _daq_stream, 'daq_unstream': _daq_unstream,
    'daq_state': _daq_state, 'daq_take': _daq_take,
}


class _Server(socketserver.ThreadingTCPServer):
    """The broker's own state: the transport, the lock, and who is using it."""
    daemon_threads = True
    allow_reuse_address = True
    until_idle = True
    #: The handlers that use the port: each names its session.
    users: set
    #: Set by `serve()` once the port is open: the wire, its name, and
    #: the one lock every request takes.
    transport: Any
    serial_port: Any
    lock: threading.Lock
    #: How long an idle broker waits for the next client, seconds. Long
    #: enough to hop between menu views; short enough that the port frees
    #: itself within a minute of real abandonment. Zero in the tests, so
    #: one test's broker cannot linger on the port and answer the next
    #: test's clients. stand_down stays immediate for whoever asks for the
    #: port by name.
    linger = 45.0
    ever_used = False

    #: The shared ring, and the thread that fills it. One reader of the
    #: board, many readers of the ring: the link is a single wire and a
    #: second drainer would take records the first never sees, so the
    #: broker drains it once and every client reads its own way through
    #: `coaxial.acquire.fanout` from its own cursor.
    fanout = None
    #: Which unit the ring is being filled from.
    stream_unit = 1
    #: Last unit addressed by a client, used by the keepalive probe.
    last_unit = 1
    #: Physical port kind ('debug probe', 'RS485', or None).
    kind: str | None = None
    #: (the thread that drains it, what stops it) while the ring is filled, else None.
    _streamer = None

    #: Records a client asks for in one go. Whole replies only - the board
    #: fits four or so in a PDU, and asking for more is a loop here.
    STREAM_BATCH = 0

    #: When a board frame last went out on anybody's behalf - clients and
    #: the keepalive both stamp it.
    heard = 0.0
    #: Seconds of client silence before the broker speaks for them. The
    #: firmware drops a silent host's rail claims after 10 s
    #: (BOARD_POWER_HOST_QUIET_MS) - right for a killed script, wrong for
    #: an operator thinking between chat turns. The margin is 3x.
    KEEPALIVE = 3.0

    def _s_lock(self):
        lock = getattr(self, '_stream_guard', None)
        if lock is not None:
            return lock
        with self.lock:
            lock = getattr(self, '_stream_guard', None)
            if lock is None:
                lock = self._stream_guard = threading.RLock()
        return lock

    @property
    def clients(self):
        """How many use the port."""
        return len(self.users)

    @property
    def streaming(self):
        """Whether the ring is being filled."""
        return self._streamer is not None

    def stream(self, stride, records, unit=1):
        """Start draining unit `unit` into a ring of `records`, or resize it.
        """
        with self._s_lock():
            with self.lock:
                same = (self.fanout is not None
                        and self.fanout.stride == stride
                        and self.fanout.capacity == records
                        and self.stream_unit == unit)
            if same and self.streaming:
                return
            self.unstream()
            self.fanout = Fanout(stride, records)
            self.stream_unit = unit
            stop = threading.Event()
            thread = threading.Thread(target=_stream_loop, args=(self, self.fanout, self.stream_unit, stop),
                                      name='broker-daq', daemon=True)
            self._streamer = thread, stop
            thread.start()

    def unstream(self):
        """Stop draining. What the ring holds stays readable."""
        with self._s_lock():
            if self._streamer is None:
                return
            thread, stop = self._streamer
            stop.set()
            thread.join(2.0)
            self._streamer = None

    def spoke(self):
        self.heard = time.perf_counter()

    def tick(self, stop):
        """One version read per KEEPALIVE of quiet, only while somebody is
        attached.
        """

        while not stop.wait(0.5):
            if self.clients <= 0:
                continue
            if time.perf_counter() - self.heard < self.KEEPALIVE:
                continue
            with suppress(RigError, OSError):
                with self.lock:
                    self.transport.request(self.last_unit, protocol.VERSION, b'')
                self.spoke()

    def retrying(self, unit, function, payload, exact_payload,
                 timeout, reply_shape=None):
        """One request, and one re-open if the board went quiet."""
        with suppress(NoReplyError):
            return self.transport.request(unit, function, payload,
                                          exact_payload, timeout, reply_shape)

        if self.kind == 'RS485' or not hasattr(self.transport, 'write_text'):
            raise NoReplyError('unit %d, fc 0x%02X: no reply' % (unit, function))
        hand_to_binary(self.transport)
        return self.transport.request(unit, function, payload,
                                      exact_payload, timeout, reply_shape)


def _stand_down_when_idle(served, initial=False):
    """Shut `served` down once zero clients remain attached across `served.linger` s."""
    deadline = time.perf_counter() + served.linger
    while time.perf_counter() < deadline:
        time.sleep(min(0.5, max(0.01, deadline - time.perf_counter())))
        with served.lock:
            if served.clients or (initial and getattr(served, 'ever_used', False)):
                return                     # somebody came back - stay up
    with served.lock:
        if served.clients or (initial and getattr(served, 'ever_used', False)):
            return
    served.shutdown()


def _stream_loop(served, fanout, unit, stop):
    """Drain the board into the ring until told to stop."""

    payload = bytes([protocol.DEVICE_DAQ, 4, 0])
    stride = fanout.stride
    idle = IDLE_S
    while not stop.is_set():
        try:
            with served.lock:
                reply = served.transport.request(unit, protocol.DEVICE,
                                                 payload)
            served.spoke()
        except errors.LINK_FAULTS:
            # A quiet board is not a reason to stop streaming: the task may be
            # between configurations, and the next turn asks again.
            stop.wait(LOOK_S)
            continue
        got = reply[0] if reply else 0
        if got:
            fanout.put(reply[1:1 + got * stride])
        else:
            stop.wait(idle)


def serving(where=None):
    """What the address file `where` (as `serve`) says is served, or None.
    Does not connect.
    """
    try:
        with open(where or WHERE, encoding='utf-8') as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return None


def clients(address=(HOST, PORT)):
    """How many sessions are using the broker. None if none is serving."""
    reached = attach(address, timeout=2.0)
    if reached is None:
        return None
    try:
        return reached.clients()
    finally:
        reached.close()


def stand_down(address=(HOST, PORT), wait=5.0):
    """Ask a broker to give the port back. True once nothing answers."""

    reached = attach(address, timeout=2.0)
    if reached is None:
        return True
    try:
        reached.stand_down()
    except errors.RigError:
        # The broker says no by refusing, and this function answers `did it`.
        return False
    finally:
        reached.close()

    until = time.perf_counter() + wait
    while time.perf_counter() < until:
        probe = attach(address, timeout=0.5)
        if probe is None:
            return True
        probe.close()
        time.sleep(LOOK_S)
    return False


def attach(address=(HOST, PORT), timeout=10.0):
    """A BrokerTransport, or None if nothing is serving."""
    try:
        return BrokerTransport(address, timeout, connect_s=CONNECT_S,
                               connect_fn=socket.create_connection)
    except (OSError, errors.ConnectError, errors.NoReplyError):
        return None


def _kind(port):
    """`debug probe` or `RS485`, off the port listing. None if it cannot say."""
    with suppress(OSError):                 # the port listing, not fatal
        return ports.kind_of(port)
    return None


def detach_daemon(proc):
    """Release `proc` handle without triggering `Popen.__del__` `ResourceWarning` on exit."""
    if sys.platform != 'win32':
        threading.Thread(target=proc.wait, daemon=True).start()
        return
    handle = getattr(proc, '_handle', None)
    if handle is not None:
        with suppress(Exception):
            handle.Close()
    proc.returncode = 0


def spawn(port, baud=links.BAUD, wait=8.0):
    """Start a broker for `port` in its own process. True if it came up."""

    script = os.path.join(ROOT, 'tools', 'target', SERVED_BY)
    try:
        proc = subprocess.Popen(
            [sys.executable, script, '--port', port, '--baud', str(baud)],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, cwd=ROOT)
    except OSError:
        return False

    try:
        until = time.perf_counter() + wait
        while time.perf_counter() < until:
            said = serving() or {}
            ours = said.get('serial') == port and said.get('pid') in (None, proc.pid)
            probe = attach((said.get('host', HOST), said.get('tcp', PORT)), timeout=0.5) if ours else None
            if probe is not None:
                probe.close()
                detach_daemon(proc)
                return True
            if proc.poll() is not None:
                proc.wait()
                return False
            time.sleep(LOOK_S)
    except BaseException:
        _stopped(proc)
        raise
    _stopped(proc)
    return False


def _stopped(proc):
    """`proc`, a broker that did not come up, ended: terminated where it runs, killed where that is not enough,
    waited for."""
    if proc.poll() is None:
        with suppress(OSError):
            proc.terminate()
        try:
            proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            with suppress(OSError):
                proc.kill()
            with suppress(OSError, subprocess.TimeoutExpired):
                proc.wait(timeout=2.0)
    else:
        proc.wait()


def _remove_own_addr(where):
    """Remove address file `where` only when the record still belongs to this process."""
    if (serving(where) or {}).get('pid') == os.getpid():
        with suppress(OSError):
            os.remove(where)


def serve(port, baud=links.BAUD, address=(HOST, PORT), transport=None,
          until_idle=True, linger=45.0, where=None):
    """Own the port and answer for it until interrupted, saying so in the
    address file `where` (None: WHERE, read at the call).
    """
    where = where or WHERE
    handed = transport is not None
    kind = _kind(port)
    server, quiet, wrote = None, threading.Event(), False
    try:
        if not handed:
            transport = Transport(port, baud)
            hand_to_binary(transport)
        server = _Server(address, _Handler)
        server.transport = transport
        server.serial_port = port
        server.kind = kind
        server.lock = threading.Lock()
        server.until_idle = until_idle
        server.linger = linger
        server.ever_used = False
        server.users = set()
        threading.Thread(target=server.tick, args=(quiet,), daemon=True).start()
        if until_idle and linger > 0.0:
            threading.Thread(target=_stand_down_when_idle, args=(server, True), daemon=True).start()

        # The kind too: debug probe or RS485.
        bound_host, bound_port = server.server_address[:2]
        payload = json.dumps({'serial': port, 'pid': os.getpid(), 'kind': kind,
                              'host': bound_host, 'tcp': bound_port})
        tmp_where = '%s.tmp.%d' % (where, os.getpid())
        with open(tmp_where, 'w', encoding='utf-8') as handle:
            handle.write(payload)
        os.replace(tmp_where, where)
        wrote = True
        server.serve_forever()
    finally:
        quiet.set()
        if server is not None:
            with suppress(Exception):
                server.unstream()
            server.server_close()
        if not handed and transport is not None:
            with suppress(Exception):
                transport.close()
        if wrote:
            _remove_own_addr(where)
