"""The library's session: one lazily-opened board connection, opened through `open_session`.

The rig, the MCP server and the model runner all open it.
"""
import collections
import os

from coaxial.comm import broker, ports, protocol
from coaxial.comm.transport import url_buses
from coaxial.devices.board import connect, disconnect, scan
from coaxial.errors import BootloaderError, RigError
from coaxial.simulated import SimulatedSession
from machine.rig import links


# `kind` is the *communication interface type*: how the host reaches the bus,
# which is not the same question as which device is on it.
INTERFACE = {'probe': 'debug probe', 'serial': 'RS485', 'url': 'url', 'emulator': 'emulated MCU',
             None: 'simulated'}

#: URL schemes that name an emulated board, the firmware real and the board not: the image on
#: Renode (tools.emu), its C on this host (tools.cores.native).
EMULATED = ('emulator', 'native')


#: What stands in where nothing answers: `emulated` - native:// where a C compiler builds it,
#: else Renode where it runs here, else the stand-in - or `simulated`, the stand-in at once
#: (the offline gate's).
FALLBACK = os.environ.get('COAXIAL_FALLBACK', 'emulated')


def fallback_url():
    """The emulated board URL when nothing answers on a port, or None."""
    if FALLBACK != 'emulated':
        return None
    try:
        from tools.cores.build import find_cc
        if find_cc() is not None:
            return links.NATIVE_URL
    except ImportError:
        pass
    try:
        from tools.emu.emulator import ELF, find_renode
    except ImportError:
        return None
    return links.EMULATOR_URL if find_renode() is not None and os.path.exists(ELF) else None


def emulator_here():
    """Whether this host runs its firmware emulated when nothing answers."""
    return fallback_url() is not None

Origin = collections.namedtuple(
    'Origin', 'real port baud kind label interface unit')



def _node(unit, where=None):
    """The node half of the prompt tag: which one, or all of them."""
    if unit == protocol.BROADCAST:
        return 'ALL NODES'
    if where:
        return 'node %d %s' % (unit, where)
    return 'node %d' % unit


def _label(real, port, kind, fell_back=False):
    """What the prompt and every suite header say the session is talking to."""
    if not real and fell_back:
        return 'Simulated - nothing answered on %s' % port
    if not real:
        return 'Simulated'
    if kind == 'probe':
        return 'JTAG and %s' % port
    if kind == 'url':
        return port
    if kind == 'emulator':
        return 'Emulated MCU at %s' % port
    return 'RS485 at %s' % port


def url_kind(port):
    """An Origin's kind for a URL port: `emulator` for an emulated MCU, else `url`."""
    return 'emulator' if port.split('://')[0] in EMULATED else 'url'


def standing(origin):
    """What a session talks to, in a word: live, emulated or simulated."""
    if origin.kind == 'emulator':
        return 'emulated'
    return 'live' if origin.real else 'simulated'


def tag(origin, unit=None, where=None):
    """What the prompt shows: the interface, then the node."""
    unit = origin.unit if unit is None else unit
    return '%s, %s' % (origin.label, _node(unit, where))


def answers(served, unit=1):
    """Whether the board behind the broker answers, not just the broker."""
    # Long enough for the broker's own answer: it gives the board a second and
    # retries once across a console handover before saying no.
    reached = broker.attach((served.get('host', broker.HOST),
                             served.get('tcp', broker.PORT)), timeout=6.0)
    if reached is None:
        return False
    try:
        return reached.answers(unit)
    except (RigError, OSError):
        # OSError too: the socket read times out before the broker gives up on
        # a silent board - it retries the request across a console handover
        # first - and a timeout is a no-answer like any other.
        return False
    finally:
        reached.close()


def board_answers(port=None, baud=links.BAUD, unit=1):
    """Whether a board answers anywhere, without opening a session - or, for a URL, whether
    one opened on it does."""
    if port and '://' in port:
        session = Session(port, baud, unit)
        try:
            session.info()
            return True
        except RigError:
            return False
        finally:
            session.close()
    served = broker.serving()
    if served and answers(served, unit):
        return True

    found, _kind = ports.discover(port, baud, unit)
    return found is not None


def _shared(served, baud, unit):
    """`(session, origin)` on the port another process's broker serves, as its address file `served` says."""
    held = served.get('kind')
    return (Session(served['serial'], baud, unit),
            Origin(True, served['serial'], baud, held,
                   _label(True, served['serial'], held) + ' - shared',
                   INTERFACE.get(held, held), unit))


def _on_emulator(port, baud, unit):
    """`(session, origin)` on this host's firmware, `native://` or Renode's, nothing having answered on `port`."""
    url = fallback_url() or links.NATIVE_URL
    return (Session(url, baud, unit),
            Origin(True, url, baud, 'emulator',
                   'Emulated MCU - nothing answered on %s' % port,
                   INTERFACE['emulator'], unit))


def _found(port, baud, unit, only):
    """`(device, kind)` of the port an application answers on, `(None, None)` where none does. A port that
    answers as a bootloader instead is refused as a board to recover (`BootloaderError`), never a fallback's
    cue."""
    found, kind = ports.discover(port, baud, unit, only=only)
    if found is None:
        waits = ports.in_bootloader(port, baud, unit, only=only)[0]
        if waits is not None:
            raise BootloaderError('unit %d on %s answers from the bootloader, not as an application: a board '
                                  'to recover, not an absent one' % (unit, waits), waits)
    return found, kind


def open_session(port=None, baud=links.BAUD, unit=1, simulated=None, only=None):
    """`(session, origin)` - the board, or a stand-in for it."""
    kind = None
    fell_back = False

    # A URL - tools.cores' fakeboard:// - is named, never discovered, and this process's
    # own: no broker serves it and none is spawned for it.
    if port and '://' in port and not simulated:
        kind = url_kind(port)
        return (Session(port, baud, unit),
                Origin(True, port, baud, kind, _label(True, port, kind), INTERFACE[kind], unit))

    # A broker is the board.
    served = broker.serving() if only is None else None
    if served and simulated is not True and answers(served, unit):
        return _shared(served, baud, unit)

    if simulated is None:
        found, kind = _found(port, baud, unit, only)
        simulated = found is None
        fell_back = simulated
        # Nothing answered: this host's firmware on native:// (or Renode), where one runs here.
        if fell_back and emulator_here():
            return _on_emulator(port, baud, unit)
        port = port if found is None else found
    elif not simulated:
        kind = ports.kind_of(port)

    if simulated:
        return (SimulatedSession(port, baud, unit),
                Origin(False, port, baud, None,
                       _label(False, port, None, fell_back),
                       INTERFACE[None], unit))
    # A broker for it, now that the probe has let the port go.
    broker.spawn(port, baud)

    if port is None:
        raise RigError('no port to open - none given and none found')
    return (Session(port, baud, unit),
            Origin(True, port, baud, kind, _label(True, port, kind),
                   INTERFACE.get(kind, kind), unit))


class Session:
    """One transport and the board on it."""

    #: Read by anything that must not mistake a stand-in for a board.
    simulated = False

    def __init__(self, port=links.PORT, baud=links.BAUD, unit=1):
        self.port = port
        self.baud = baud
        self.unit = unit
        self._board = None
        self._info = None

    @property
    def board(self):
        """The connected board, opening the link on first use."""
        if self._board is None:
            self._board = connect([(self.unit, self.baud, self.port)])[0]
        return self._board

    @property
    def attached(self):
        """The board when the link is already open, else None - never opens
        anything, unlike `board`.
        """
        return self._board

    @property
    def bus(self):
        """The segment this session is on: a real bus is a serial segment, and
        its label is its port.
        """
        return self.port

    def info(self, refresh=False):
        """Version, clock and channel table, cached: none of it changes at
        run time, and re-reading it on every call is the waste this
        server exists to avoid.
        """
        if self._info is None or refresh:
            board = self.board
            self._info = (board.version_info or board.probe(),
                          board.system.clock(),
                          board.analog.channels(refresh=refresh))
        return self._info

    def buses(self):
        """[(label, what it serves)] - the segments this host can reach: those a URL's
        handler names (an emulated body's limbs), else the attached one."""
        return url_buses(self.port) or [(self.port, 'the attached bus')]

    def scan(self, units=range(1, 17), bus=None):
        """[(unit, version)] for every device answering on this bus."""
        self.close()
        return scan(units, bus or self.port, self.baud)

    def use(self, unit, bus=None):
        """Point this session at another node, and another bus with it."""
        self.close()
        if bus is not None:
            self.port = bus
        self.unit = int(unit)
        return self.unit

    def close(self):
        held = vars(self)
        for live in list(held.pop('lives', {}).values()):
            try:
                live.stop()
            except Exception:
                pass
        held.pop('machines', None)
        nodes = held.pop('nodes', None)
        if nodes is not None:
            try:
                nodes.close()
            except Exception:
                pass
        for proc in held.pop('viewers', ()):
            try:
                if proc.poll() is None:
                    proc.terminate()
                proc.wait(timeout=0.5)
            except Exception:
                pass
        if self._board is None:
            return
        try:
            disconnect([self._board])
        except RigError:
            pass
        finally:
            self._board = None
            self._info = None

    def reset(self):
        """Drop the connection so the next call reopens it."""
        self.close()
