"""One board behind one class: connect, configure, trigger, read."""
import sys
import zlib
from contextlib import suppress
from typing import Any

from coaxial.acquire.acquisition import Acquisition
from coaxial.acquire.clock import NTP_SERVER
from coaxial.acquire.stream import TaskStream
from coaxial.comm.hostclock import clock_of
from coaxial.acquire.task import Task
from coaxial.comm import broker, session as sessionmod
from coaxial.comm.transport import Transport
from coaxial.control.motion import Motion
from coaxial.devices import boot as bootmod, images, loads, owning
from coaxial.devices.board import Board, url_transport
from coaxial.devices.gates import GateStage
from coaxial.errors import LINK_FAULTS, AbsentError, ConnectError, RigError
from coaxial.model import thermal
from machine.rig import links
from machine.rig.modes import EMULATED, HARDWARE, SIMULATED, ExecutionMode


def _subsystem_names():
    """The board's subsystem names, off its declaration, plus `gates` and
    `daq`.
    """
    return frozenset(Board.parts()) | {'gates', 'daq'}


#: Where a machine discovered EMULATED runs: the stand-in's fleet emulated.
EMULATOR_BODY_URL = links.EMULATOR_URL + '?body=humanoid'
#: The host's native board that carries the robot's every one.
NATIVE_BODY_URL = links.NATIVE_URL + '?body=humanoid'


class Later:

    """A subsystem named before its session is open."""

    def __init__(self, device, name):
        self._device, self._name = device, name

    def open(self):
        """Open the device this handle belongs to. Returns the live handle."""
        self._device.open()
        return getattr(self._device, self._name)

    def _live(self):
        if self._device.board is None:
            raise RigError(
                '%s is a handle on a session that is not open yet - '
                'open() on the handle, or on the device, is what makes the session live'
                % self._name)
        return getattr(self._device, self._name)

    def __getattr__(self, attr):
        return getattr(self._live(), attr)

    def __repr__(self):
        if self._device.board is None:
            return ('<%s of a session not yet open - open() opens the session>'
                    % self._name)
        return repr(self._live())


#: What the acquisition front door answers. A whitelist, not everything:
#: `daq.write` reaching the pin writer would put the device vocabulary
#: behind the wrong name.
DAQ_DOOR = ('configure', 'shape', 'ladder', 'tone', 'start', 'stop', 'collect', 'sweep_rate',
            'state', 'acquire', 'latest', 'blocks', 'read_buffer',
            'buffered', 'channels', 'outputs', 'catalogue', 'pick', 'read',
            'configure_buffer', 'capture', 'enable', 'disable',
            'channel_names', 'columns', 'series', 'frame', 'frames',
            'history')


class DaqView:

    """The acquisition front door, as its own handle."""

    def __init__(self, device):
        self._device = device

    def open(self):
        """Open the device this handle belongs to."""
        self._device.open()
        return self

    def close(self):
        """End the acquisition: the task stopped, what it buffered still
        readable.
        """
        self._device.stop()
        return self

    @property
    def layout(self):
        return self._device.layout

    def __getattr__(self, name):
        if name in DAQ_DOOR:
            return getattr(self._device, name)
        raise AttributeError(
            '%r is not part of the acquisition front door. The door has: open, '
            'close, layout, %s' % (name, ', '.join(DAQ_DOOR)))

    def __enter__(self):
        """Start the task, and stop it on the way out however that goes."""
        self._device.start()
        return self

    def __exit__(self, *_):
        self._device.stop()
        return False

    def __repr__(self):
        return ('<the acquisition front door - configure(), then `with` the view '
                'or start(); read()/series()/columns(); stop(), close()>')


class Coaxial63100(Task, TaskStream, Acquisition):

    """One board, one acquisition task, one clock."""

    #: The gate stage open() lays; before it a Later (__getattr__), never none.
    gates: GateStage
    #: Whether open() leaves the image step to its chain's, every node at once (`owning.own_all`): a rig's own, set
    #: before open() by what opens a chain (`coaxial.node.discover`).
    chained = False

    def __init__(self, port=None, baud=links.BAUD, unit=1, fallback=True,
                 execution_mode=HARDWARE, power_afe=False, own_image: Any = True):
        """Say where the board runs: HARDWARE on `port` alone where one is named - never another port in its
        stead -, none named on the first a board answers on, this desk's (links.PORT) first; SIMULATED the
        stand-in, EMULATED this host's image on an emulated MCU (`port` if it is an emulator:// or native://
        URL, else EMULATOR_URL). With `fallback`, where no board answers the emulator, and the stand-in
        where no emulator runs (no Renode, no image, COAXIAL_FALLBACK=simulated) - CI's host
        job, a bare machine. Nothing is opened until
        `open()`, whose image step (`own_image`, `owning.own`) asks about a real board running another
        image than this checkout's build: 'yes', 'baseline' or 'no' states the answer, a callable is
        asked, True reads $COAXIAL_IMAGE_ANSWER and says a line with none stated, False skips the step. A
        board waiting blank in its bootloader is loaded with the build."""
        self.execution_mode = ExecutionMode(execution_mode)
        if self.execution_mode is EMULATED and sessionmod.url_kind(str(port)) != 'emulator':
            port = links.EMULATOR_URL
        #: Whether a port was named: open() asks it alone, else every port, this desk's first (`open_session`).
        self._named = port is not None
        self.port: str = links.PORT if port is None else port
        self.baud = baud
        self.unit = unit
        self._fallback = fallback
        self.power_afe = power_afe
        self.own_image = own_image
        #: (path of this host's build, whether open() loaded it), or None.
        self.image_loaded = None
        #: The baseline the board runs and the rig speaks down to (`baselines.Baseline`); None on this build.
        self.baseline = None

        self.session: Any = None         # open() sets it, close() clears it
        self._board = None
        # No `self.gates = None` here: before open() the name goes through
        # __getattr__ like every subsystem, so `stage = device.gates` binds a
        # Later whose open() opens the device.
        self.daq = DaqView(self)
        # Motion, the same way: bound before open() so `device.motion` reads
        # like `device.daq`, opened lazily by its factories.
        self.motion = Motion(self)
        self._origin = None
        #: Whether the stand-in answers: asked for, or fallen back to on open().
        self.simulated = self.execution_mode is SIMULATED
        self.layout = None
        self.sync = None
        # The stamps' wrap count, carried from block to block - `_epoch` - and
        # the last stamp itself, for a block of one record's dt.
        self._last_raw = None
        self._epoch = 0
        self._last_stamp = None
        self._afe_was_on = None
        #: Whether this session holds a reference on the AFE rail, so
        #: close() releases exactly what it took and no more.
        self._afe_held = False
        # The host-side reader, alive only between start() and stop().
        self._reader = None
        self._buffer_records = self.BUFFER_RECORDS
        self._history = []
        self._asked_done = 0.0
        self._done_seen = 0
        self._cursor = 0
        self._lost = 0
        self._on_close = []

    # -- opening and closing --------------------------------------------

    def _link(self, simulated):
        """The link opened - on a node found in its bootloader once it runs (`_load_blank`), on the stand-in where
        no emulator is here -: whether an image was loaded."""
        loaded = False
        try:
            self._connect(simulated)
        except ConnectError as exc:
            waits = getattr(exc, 'port', None)       # where a bootloader answered (`BootloaderError`)
            took = self._load_blank(waits) if self.own_image and simulated is not True else None
            loaded = bool(took)
            if took is not None:
                self._connect(simulated)
            elif waits is not None:
                raise
            elif self._fallback and (self.execution_mode is EMULATED
                                     or getattr(self._origin, 'kind', None) == 'emulator'):
                self._connect(True, 'Simulated - no emulator here: %s' % exc)
            else:
                raise
        return loaded

    def open(self):
        """Open the link, bring the supply up, and hand back self."""
        if self.session is not None:
            return self

        loaded = self._link(True if self.execution_mode is SIMULATED
                            else None if self._fallback and self.execution_mode is HARDWARE else False)
        try:
            self._stood(loaded)
        except BaseException:
            # Open whole or not at all, its port let go - a refusal's, or a host from git's to open (later): a rig
            # half open was taken for an open one at the next open().
            self.close()
            raise
        return self

    def _stood(self, loaded):
        """The board just linked made the rig's: its stage, its image asked about but where one was `loaded`, an
        emulated one's world, its supply."""
        self.gates = GateStage(self.board)
        # The board's way back to its rig.
        self.board.rig = self
        self.simulated = not self.origin.real
        if self.own_image and not self.simulated and not loaded and not self.chained:
            self._own_image()
        if sessionmod.standing(self.origin) == 'emulated':
            self._in_its_world()
        if self.power_afe:
            self._take_afe()

    def _connect(self, simulated, why=None):
        """The session, and the board on it: opening the link is what finds none there - the port named alone,
        none named every port. `why` a fallback's label."""
        self.session, origin = sessionmod.open_session(
            self.port if self._named else None, baud=self.baud, unit=self.unit, simulated=simulated)
        self._origin = origin._replace(label=why) if why else origin
        self._board = self.session.board

    def _in_its_world(self):
        """An emulated MCU as its world has it: the heat on the world's clock, the stand-in's,
        and each phase spanned on the world's front end (coaxial_63100_afe.repl) as a bench
        spans it on its instrument, then zeroed with no current in it - unspanned, a phase reads
        0.64 of its current; unzeroed, its 8.7 mV zero is 0.85 A (FINDINGS)."""
        from tools.cores.native import afe_values     # the emulator's front end, where one runs
        board = self.board
        # The observer's clock and the plant's at once: a plant hasted from power-on ran the
        # MCU's node a kelvin ahead of the observer by the open (findings/emulation.md).
        board.thermal.configure(clock=thermal.HASTE)
        serial = getattr(board.transport, 'serial', None)
        heat = getattr(serial, 'heat_clock', None)
        if heat is not None:
            heat(thermal.HASTE)
        # What its world has it mounted in, its record told so.
        mounted = getattr(serial, 'mounted', None)
        if mounted:
            # A board from before MINOR 26 is told none: the observer of that firmware knows no application.
            with suppress(AbsentError):
                board.thermal.configure(application=mounted)
        cal = board.calibration.read()
        told = cal['params']['shunt_uohm'] * cal['params']['amp_gain_ppm'] * 1e-12
        ppm = int(round((told / afe_values()[0] - 1.0) * 1e6))
        for leg in range(3):
            board.calibration.set_channel(leg, cal['channels'][leg]['offset_raw'], ppm)
        # The zero against the reference: with it down every channel reads mid-scale.
        was = board.afe.is_on()
        board.afe.on()
        try:
            board.transport.sleep(self.AFE_SETTLE)
            for leg in range(3):
                board.calibration.zero(leg)
        finally:
            if not was:
                board.afe.off()

    def pilot(self, volts, hz=None, noise=0.0):
        """The master's common-mode pilot on this board's bus, the STO chain's
        (electronic_simulations/sto): its amplifier's amplitude, V (0 none), and Hz; the far
        end's 100 kHz common mode, V. An emulated bus's master or the stand-in's; a live bus's
        master is its own."""
        from coaxial.simulated.sto import PILOT_HZ
        hz = PILOT_HZ if hz is None else hz
        board = self.board
        master = (getattr(getattr(board.transport, 'serial', None), 'pilot', None)
                  or getattr(board, 'pilot', None))
        if master is None:
            raise RigError('no master to set a pilot on: %s is a live bus, and the bus\'s pilot is '
                           'what the bus\'s master sends' % self.origin.label)
        master(volts, hz, noise)

    def _load_blank(self, port=None):
        """A node in its bootloader on the port - `port` where the session found one answering, the rig's own
        else (docs/BOOT.md) - brought to run as `unit` (`_from_bootloader`): True where an image was loaded,
        False where the node was put back on one it held, None where none waits there."""
        port = port or self.port
        if port is None:
            return None
        shared = url_transport(port, self.baud)
        serial = getattr(shared, 'serial', None)
        units = getattr(serial, 'units', None)
        if shared is not None and (getattr(serial, 'console', True) or (units is not None and self.unit not in units)):
            return None
        try:
            transport = shared if shared is not None else Transport(port, self.baud)
        except ConnectError:
            return None
            transport = shared
        else:
            try:
                transport = Transport(port, self.baud)
            except ConnectError:
                return None
        app_baud = bootmod.to_bootloader(transport)
        try:
            return self._from_bootloader(transport, app_baud, port)
        finally:
            # The port back at the application's rate: a bus's adapter is the rig's too.
            transport.set_baud(app_baud)
            if shared is None:
                transport.close()

    def _from_bootloader(self, transport, app_baud, port):
        """`_load_blank`'s node on `transport`, at the bootloader's rate. One a load that stopped left at
        `unit`, or a `stay` left blank and still naming an image, is put back on that image, nothing streamed
        (`boot.resumed`, `boot.revived`), and the open asks about the image as on any board. One blank at 247
        that names none, or with nothing to go back to, takes this host's build - or the baseline a stated
        answer names (`owning.for_blank`) - at position `unit`, the load recorded."""
        blank = True
        try:
            Board(transport, unit=bootmod.BLANK_UNIT).boot.state()
        except RigError:
            blank = False
        back = (bootmod.revived if blank else bootmod.resumed)(transport, self.unit, app_baud)
        if back is not None:
            print('coaxial: unit %d waited in the bootloader on %s, %s; the image the node held (%s) runs again, '
                  'nothing streamed' % (self.unit, port, 'left blank by a stay' if blank else 'a load having stopped',
                                        '%d B, crc %08x' % back['image']), file=sys.stderr)
            return False
        if not blank and bootmod.waiting(transport, self.unit) is None:
            return None
        found = owning.for_blank(self)
        if found is None:
            return None
        path, image, now, answer, self.baseline = found
        print('coaxial: a blank node on %s; loading %s, %s (%d B, crc %08x) '
              'as unit %d' % (port, now.name, path, len(image), zlib.crc32(image), self.unit),
              file=sys.stderr)
        bootmod.from_bootloader(transport, image, self.unit, self.unit, app_baud=app_baud)
        loads.told(port, self.unit, answer, loads.BOOTLOADER, images.BLANK, now)
        self.image_loaded = (path, True)
        return True

    def _own_image(self):
        """The image step (`owning.own`, docs/BOOT.md): a board running another image than this checkout's
        build is asked about - loaded with the build, run against a supported baseline, or left - and never
        guessed; one others share is not reset under them."""
        owning.own(self)

    #: What the parts need after their rail comes up before anything talks
    #: to them. Enabling and configuring in the same breath answered SERVER
    #: DEVICE FAILURE.
    AFE_SETTLE = 0.3

    def _take_afe(self):
        """This session's own reference on the rail, and the parts' settle when
        it was this that switched the rail on.
        """
        already = self.board.afe.is_on()
        self.board.afe.on()
        self._afe_held = True
        if not already:
            clock_of(self).sleep(self.AFE_SETTLE)

    def __getattr__(self, name):
        """`device.imu` is `device.board.imu`, and it can be named early."""
        if name.startswith('_') or name in ('board', 'session'):
            raise AttributeError(name)

        board = self.__dict__.get('_board')
        if board is None:
            return self._later(name)
        try:
            return getattr(board, name)
        except AttributeError:
            raise AttributeError(
                '%r is not a subsystem of this board. The board has: %s'
                % (name, ', '.join(sorted(
                    n for n in vars(board) if not n.startswith('_')))))

    def _later(self, name):
        """A handle on a subsystem named before open(), checked against the
        board's declaration so a typo fails at the binding.
        """
        if name in _subsystem_names():
            return Later(self, name)
        raise AttributeError(
            '%r is not a subsystem of this board. The board has: %s'
            % (name, ', '.join(sorted(_subsystem_names()))))

    def _others_here(self):
        """Whether another session is on this board. False if unknowable, and on a URL's board: this
        process's own, no broker serves one (`session.open_session`) - asked all the same, a board's close
        waited a second on a broker's port nothing listens on."""
        if self.simulated or '://' in str(getattr(self._origin, 'port', '')):
            return False
        try:
            count = broker.clients()          # None: nobody is serving
        except LINK_FAULTS + (ValueError,):   # the socket, the address file
            return False
        return count is not None and count > 1

    def close(self):
        """Everything this session started, undone."""
        while self._on_close:
            with suppress(Exception):
                self._on_close.pop()()
        if self._board is not None:
            # One try per step.
            for step in (self.stop, self._release_stage, self._release_afe):
                with suppress(RigError):
                    step()
        if self.session is not None:
            self.session.close()
        self.session = self._board = None
        vars(self).pop('gates', None)      # back to a Later, reopenable

    def _release_stage(self):
        """Disarm on the way out - the safety net for a run that was killed."""
        if self.gates.armed_here or not self._others_here():
            self.board.gate_drivers.off()

    def _release_afe(self):
        """Release this session's reference; the refcount keeps the rail up
        for whoever else holds it.
        """
        if not self._afe_held:
            return
        self.board.afe.off()
        self._afe_held = False

    def __enter__(self):
        return self.open()

    def __exit__(self, *_):
        self.close()

    @property
    def board(self):
        """The board behind the session: what every subsystem holds and
        every page reads.
        """
        if self._board is None:
            raise RigError('the rig is not open - open() first, or use the rig '
                           'as a context manager')
        return self._board

    @property
    def origin(self):
        """Where the board was reached: `open_session`'s Origin, with its
        `interface`, `label` and `real`.
        """
        if self._origin is None:
            raise RigError('the rig is not open - open() first, or use the rig '
                           'as a context manager')
        return self._origin

    def __repr__(self):
        where = self._origin.label if self._origin else 'not open'
        if self._origin and self.session is None:
            where += ' closed'
        return '<Coaxial63100 %s%s>' % (
            where, ' SIMULATED' if self.simulated else '')

    # -- the clock -------------------------------------------------------

    def set_time_from_pc(self, seconds=3.0, reference='utc',
                         ntp_server=NTP_SERVER):
        """Tie the board's cycle counter to a real clock."""
        self.sync = self.board.clock.sync(
            seconds=seconds, reference=reference,
            ntp_server=ntp_server)
        return self.sync

    #: Records the host keeps when nobody has said. Ten thousand at a
    #: fifty-byte stride is half a megabyte, which is nothing at this end
    #: of the link and several seconds of headroom at the other.
    BUFFER_RECORDS = 10000

