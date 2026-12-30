"""The front page's link: whether a board answers on the pages' port, what it is, the masthead.

Watched off the frame loop (`watch_broker`, `watch_link`, `learn`) into BROKER, which the masthead
and the readout draw (`terminal.menu`).
"""
import threading
import time

from rich.text import Text

from terminal import compiling
from terminal import menu_nodes
from terminal import readout
from terminal import tier
from terminal.ui import told
from terminal.ui.chips import STAND_IN_CHIP, live, modes
from terminal.ui.stage import band_of

#: What the masthead knows. `held` is how many sessions have the port,
#: `board` whether one answers anywhere at all - None until asked, 'emulated' where none does
#: and the pages open the emulator;
#: `identity` what the readout prints, off the bus once it is known.
BROKER: dict = {'held': None, 'board': None, 'identity': None,
                 'said': None}
#: Held while a link's watcher writes what it learned, and while L moves the link (`main`'s retier):
#: a watcher of the port left behind writes nothing after.
BROKER_LOCK = threading.Lock()


def learn(port, simulated, stop=None):
    """The readout's identity off the bus - the board's when one answers,
    the stand-in's when none does - read once through a short session and
    closed again, off the frame loop; kept unless the link moved on (`stop`).
    """
    from coaxial.errors import LINK_FAULTS, RigError

    try:
        learned = {'identity': readout.identity_of(port, simulated), 'said': None}
    except LINK_FAULTS + (RigError, ValueError) as exc:
        learned = {'identity': None, 'said': str(exc)}
    with BROKER_LOCK:
        if stop is None or not stop.is_set():
            BROKER.update(learned)

#: How often the front page re-asks whether a board answers. The broker
#: question is a socket connect; this one probes every port and was
#: measured at 8.4 s with the board unpowered, so it is asked once on the
#: way up and sparingly after.
PROBE_EVERY = 30.0

#: The most a smoke run waits for a port's first identity, s: the probe's 8.4 s, and native's
#: build before its first answer.
FIRST_IDENTITY_S = 60.0


def watch_broker(stop=None):
    """Keep the masthead's broker status fresh, off the frame loop."""
    from coaxial.comm import broker
    from coaxial.errors import LINK_FAULTS

    while stop is None or not stop.is_set():
        try:
            # Nobody serving means no connect: the file outlives a killed
            # broker, and a connect nothing answers takes its full 2 s.
            count = broker.clients() if broker.serving() else None
        except LINK_FAULTS + (ValueError,):   # the socket, the address file
            count = None
        # The broker holding the port is a session; its clients ride on it.
        BROKER['held'] = count + 1 if count is not None else 0
        if stop is None:
            time.sleep(3.0)
            continue
        if stop.wait(3.0):
            return


def _rested(stop, seconds):
    """`seconds` waited, or till `stop` is set: whether it is."""
    if stop is not None:
        return stop.wait(seconds)
    time.sleep(seconds)
    return False


def _native_board(port):
    """This host's own C made and its limb up for a native URL's pages, its making told while it lasts."""
    from tools.cores import native, native_library
    cold_board = not native_library.current()
    if cold_board:
        compiling.note('board', 'STM32H753 NATIVE FIRMWARE & WORLD C11')
    try:
        native.limb_for(str(port))
    except RuntimeError:
        pass
    finally:
        if cold_board:
            compiling.done('board')


def watch_link(port, stop=None):
    """Whether a board answers on `port`, that port alone, on its own slow clock; where none does, whether the
    pages open the emulator (coaxial.comm.session.emulator_here). An emulated URL is asked nothing:
    its boards are the pages' own. Asked on, its session shared the line with
    the page's - a hand-off into binary between a page's request and its reply - and the
    attitude page stood still 5 s at a time."""
    from coaxial.comm.session import board_answers, emulator_here
    from machine.rig.links import EMULATOR_URL
    from coaxial.errors import LINK_FAULTS

    stopped = lambda: stop is not None and stop.is_set()
    while not stopped():
        native = str(port).startswith('native:')
        if native:
            _native_board(port)
        if native and stopped():
            return
        # An emulated URL's boards are the pages' own, laid as a page opens and stopped as it ends: the front
        # page asks none of them - asked, it started a Renode of its own that stood beside every page and was
        # left on the front page after them till the terminal ended. The front page's readout the stand-in's.
        emulated = str(port).startswith(EMULATOR_URL)   # Renode's; native:// is this host's own C
        try:
            answered = False if emulated else board_answers(port)
        except LINK_FAULTS:
            answered = False
        board = answered or ('emulated' if emulator_here() else False)
        with BROKER_LOCK:
            if stopped():
                return
            BROKER['board'] = board
        # The readout follows the link: the board's own identity once one
        # answers, the stand-in's until then, and again if it moves.
        real_board = bool(answered and not emulated)
        known = BROKER.get('identity')
        if known is None or known['real'] != real_board:
            learn(port, not real_board, stop)
        if emulated or _rested(stop, PROBE_EVERY):
            return


#: The masthead's word where the pages' serial port has no board on it: they open this host's firmware.
NO_BOARD = Text(' NO BOARD ', style='bar.dim')


def tag_of(port, simulated=False, page=None, free=None, has_renode=None):
    """The masthead's right end: SIM EMU NAT with the pages' tier lit (`terminal.tier`) - none and
    STAND-IN on the stand-in -, followed by the colour-coded node/capacity rack (`menu_nodes.band_rack`)
    and link status: PROBING until asked, STAND-IN where nothing answers, NO BOARD on a serial port none
    answers, LIVE and its sessions where one does."""
    from coaxial.comm.session import url_kind

    plan = menu_nodes.plan_of(page, port, simulated, board=BROKER['board'], free=free, has_renode=has_renode)
    rack = menu_nodes.band_rack(plan)
    if simulated:
        return Text.assemble(told.chips(''), modes(None, live=False), STAND_IN_CHIP, rack)
    held, board = BROKER['held'], BROKER['board']
    if board is None or held is None:
        link = Text(' LINK: PROBING ', style='bar.dim')
    elif board is False:
        link = STAND_IN_CHIP
    elif url_kind(str(port)) == 'emulator':
        link = Text('')
    elif board == 'emulated':
        link = NO_BOARD
    else:
        link = live(held) if held else Text('')
    return Text.assemble(told.chips(port), modes(tier.of(port), live=False), rack, link)


def masthead(port, simulated=False, page=None, fusta=None):
    """The top strip: the views' band, the pages' port and FuSta Ethernet host, tier, rack and link."""
    from terminal import fusta_link
    target = fusta or fusta_link.current()
    return band_of('COAXIAL 63100', 'PORT: %s  FUSTA: %s' % (port or 'none listed', target),
                   tag_of(port, simulated, page=page))
