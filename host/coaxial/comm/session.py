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
    """Whether a board answers - on `port` alone where one is named, anywhere where none is -, without opening a
    session - or, for a URL, whether one opened on it does."""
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
    if _serves(served, port, bool(port)) and answers(served, unit):
        return True
    if port:
        return ports.probe(port, baud, unit)

    found, _kind = ports.discover(port, baud, unit)
    return found is not None


def _serves(served, port, named):
    """Whether the broker of address file `served` is the board's: `port`'s own where it is `named`, any where
    none is - one serving another port never answers in its stead."""
    return bool(served) and (not named or served.get('serial') == port)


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


def _found(port, baud, unit, only, named):
    """`(device, kind)` of the port an application answers on - `port` alone where it is `named`, else the first
    `ports.discover` finds, `port` asked first -, `(None, None)` where none does. A port that answers as a
    bootloader instead - the one named, else the first `ports.in_bootloader` finds - is refused as a board to
    recover (`BootloaderError`), never a fallback's cue."""
    if named:
        found = port if ports.probe(port, baud, unit) else None
        kind = None if found is None else ports.kind_of(port)
        waits = port if found is None and ports.sits(port, baud, unit) else None
    else:
        found, kind = ports.discover(port, baud, unit, only=only)
        waits = None if found is not None else ports.in_bootloader(port, baud, unit, only=only)[0]
    if waits is not None:
        raise BootloaderError('unit %d on %s answers from the bootloader, not as an application: a board '
                              'to recover, not an absent one' % (unit, waits), waits)
    return found, kind


def open_session(port=None, baud=links.BAUD, unit=1, simulated=None, only=None):
    """`(session, origin)` - the board, or a stand-in for it: on `port` alone where one is named, another port
    never answering in its stead; none named, on the first a board answers on, this desk's (`links.PORT`) first."""
    kind = None
    fell_back = False

    # A URL - tools.cores' fakeboard:// - is named, never discovered, and this process's
    # own: no broker serves it and none is spawned for it.
    if port and '://' in port and not simulated:
        kind = url_kind(port)
        return (Session(port, baud, unit),
                Origin(True, port, baud, kind, _label(True, port, kind), INTERFACE[kind], unit))
    named, port = bool(port), port or links.PORT

    # A broker is the board: the named port's own, any where none is named.
    served = broker.serving() if only is None else None
    if _serves(served, port, named) and simulated is not True and answers(served, unit):
        return _shared(served, baud, unit)

    if simulated is None:
        found, kind = _found(port, baud, unit, only, named)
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
        #: The link once open: [its board, what `info` read of it - none yet]. No info outlives its board.
        self._link: list | None = None

    @property
    def board(self):
        """The connected board, opening the link on first use."""
        if self._link is None:
            self._link = [connect([(self.unit, self.baud, self.port)])[0], None]
        return self._link[0]

    @property
    def attached(self):
        """The board when the link is already open, else None - never opens
        anything, unlike `board`.
        """
        return None if self._link is None else self._link[0]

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
        board = self.board
        link = self._link
        assert link is not None
        if link[1] is None or refresh:
            link[1] = (board.version_info or board.probe(),
                       board.system.clock(),
                       board.analog.channels(refresh=refresh))
        return link[1]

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
        link, self._link = self._link, None
        if link is None:
            return
        try:
            disconnect([link[0]])
        except RigError:
            pass

    def reset(self):
        """Drop the connection so the next call reopens it."""
        self.close()
