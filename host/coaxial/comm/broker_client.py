"""Loopback JSON-line client transport for the serial session broker (`coaxial.comm.broker`)."""
import json
import os
import socket
import sys
import threading
import time
from contextlib import suppress

from coaxial import errors
from coaxial.comm.hostclock import WALL
from machine.rig import links

#: Loopback only. The board is a bench instrument on somebody's desk, and a
#: broker on 0.0.0.0 is that desk's power stage on the network.
HOST = links.LOOPBACK
PORT = 8763
CONNECT_S = 1.0
#: What a session is called that told the broker no name: a client older than the name.
UNNAMED = 'a session that names none'
#: The file a package run as a module starts as (`python -m terminal`): told by the package's folder.
RUN_AS_MODULE = '__main__.py'


def who():
    """This process as a broker names a session of its: its pid and what it was started as - a package run
    as a module by the package's name, `terminal imu`."""
    path = sys.argv[0] if sys.argv and sys.argv[0] else 'python'
    name = os.path.basename(path)
    if name == RUN_AS_MODULE:
        name = os.path.basename(os.path.dirname(os.path.abspath(path)))
    return 'pid %d %s' % (os.getpid(), ' '.join([name] + sys.argv[1:3]))


def line(payload):
    return (json.dumps(payload) + '\n').encode('utf-8')


def _rebuild(answer):
    """The exception the far side raised, as itself."""
    kind = getattr(errors, answer['error'], errors.RigError)
    fields = answer.get('fields') or {}
    if fields:
        with suppress(TypeError):
            return kind(**fields)
    try:
        return kind(answer['message'])
    except TypeError:
        return errors.RigError('%s: %s' % (answer['error'], answer['message']))


class BrokerTransport:

    """A Transport that forwards instead of driving a UART."""

    proven_dispatch = False
    time_scale = 1.0
    clock = WALL

    @staticmethod
    def sleep(seconds):
        time.sleep(seconds)

    def __init__(self, address=(HOST, PORT), timeout=10.0, connect_s=CONNECT_S,
                 connect_fn=None):
        self.address = address
        self.port = '?'
        self._lock = threading.Lock()
        make_conn = socket.create_connection if connect_fn is None else connect_fn
        sock = make_conn(address, timeout=connect_s)
        try:
            sock.settimeout(timeout)
            f = sock.makefile('rwb')
        except BaseException:
            with suppress(OSError):
                sock.close()
            raise
        self._sock = sock
        self._file = f
        try:
            self.baud = self._ask({'op': 'baud'})['baud']
            self.port = self._ask({'op': 'port'})['port']
        except BaseException:
            self.close()
            raise

    def _ask(self, message):
        try:
            with self._lock:
                self._file.write(line(dict(message, who=who())))
                self._file.flush()
                raw = self._file.readline()
        except ValueError as exc:
            raise errors.ConnectError("the session broker's connection for %s is closed: %s"
                                      % (self.port, exc)) from exc
        except TimeoutError as exc:
            self.close()
            raise errors.NoReplyError(
                'the session broker timed out serving %s: %s' % (self.port, exc)) from exc
        except OSError as exc:
            self.close()
            raise errors.ConnectError(
                'the session broker connection for %s failed: %s' % (self.port, exc)) from exc

        if not raw:
            raise errors.NoReplyError(
                'the session broker closed the connection - it was serving '
                '%s and is not there now' % self.port)

        try:
            answer = json.loads(raw.decode('utf-8'))
        except ValueError:
            raise errors.NoReplyError(
                'the session broker sent half a reply - it was serving %s'
                % self.port) from None
        if 'error' in answer:
            raise _rebuild(answer)
        return answer

    def request(self, unit, function, payload=b'', exact_payload=None,
                timeout=None, reply_shape=None):
        got = self._ask({'op': 'request', 'unit': unit, 'function': function,
                         'payload': bytes(payload).hex(),
                         'exact_payload': exact_payload, 'timeout': timeout,
                         'reply_shape': reply_shape})
        return bytes.fromhex(got['payload'])

    def stream(self, stride, records, unit=1):
        """Ask the broker to drain unit `unit` into a ring of `records`."""
        return self._ask({'op': 'daq_stream', 'stride': stride,
                          'records': records, 'unit': unit})

    def unstream(self):
        return self._ask({'op': 'daq_unstream'})

    def stream_state(self):
        return self._ask({'op': 'daq_state'})

    def take(self, cursor, most=0):
        """Records from `cursor`. (blob, first, lost, next)."""
        got = self._ask({'op': 'daq_take', 'from': cursor, 'max': most})
        return (bytes.fromhex(got['blob']), got['first'], got['lost'],
                got['next'])

    def broadcast(self, function, payload=b'', settle=0.05):
        self._ask({'op': 'broadcast', 'function': function,
                   'payload': bytes(payload).hex(), 'settle': settle})
        return None

    def answers(self, unit=1):
        """Whether the board behind the broker replies."""
        return bool(self._ask({'op': 'answers', 'unit': unit})['answers'])

    def clients(self):
        """How many sessions are using the broker."""
        return self._ask({'op': 'clients'})['clients']

    def sessions(self):
        """Who is using the broker, a name a session (`who`); a broker older than the op tells none: the
        count's worth of 'a session that names none'."""
        try:
            return list(self._ask({'op': 'sessions'})['sessions'])
        except errors.RigError:
            return [UNNAMED] * self.clients()

    def stand_down(self):
        """Ask the broker to give the port back: DeviceStateError if in use."""
        self._ask({'op': 'stand_down'})

    @property
    def is_open(self):
        """Whether this client is still connected. Always False here."""
        return False

    def close(self):
        """Drop this client. The broker and the board carry on."""
        with suppress(OSError):
            self._file.close()
        with suppress(OSError):
            self._sock.close()
