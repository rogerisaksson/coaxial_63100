"""`native://`: the firmware's comms/ and board layer on this host, at the part's pace.

    import tools.cores.native                                           # registers the scheme
    Coaxial63100(port='native://').open()                               # one board, its console
    Coaxial63100(port='native://?world=bench').open()
    Coaxial63100(port='native://?nodes=4&world=humanoid_leg', unit=3).open()  # a limb's bus
    Coaxial63100(port='native://?body=humanoid&bus=LL', unit=2).open()  # the left knee
    Nodes.discover(port='native://?body=humanoid', execution_mode=EMULATED)  # the fleet

The real-time engine for SIL and HIL. board/src's stage, triple, meter, power, STO chain, A1335
and BNO085 drivers and drive, with comms/ over the fake board (tools.cores.fakeboard), on
board/native's chip - TIM1, ADC1-3, SPI2 and SPI4 with DMA1, the front end, the A1335, the
BNO085: Renode's models in C. Each board is a copy of the library, its statics its own; a
limb's boards share a world (world/, a library of its own) and one RS485 bus, and a thread
holds their clocks to the wall's in lockstep, limbs on the host's cores side by side. An
exchange takes its line time off the wall, a lag past half its board's host quiet forgiven
(`Limb.send`). Built and powered at a URL's first open in a
process, it runs on across sessions. Not the Cortex-M: validation is Renode's (emulator://).
"""
import contextlib
import ctypes
import glob
import itertools
import os
import re
import shutil
import threading
import time
import urllib.parse

import serial

from coaxial.model.thermal_app import APPLICATIONS
from coaxial.simulated.sto import PILOT_HZ
from tools import REPO
from tools.cores import fakeboard
from tools.cores.build import FAST, OUT, cached, find_cc, is_built
from tools.cores.model import built
from tools.cores.native_board import Board, World
from tools.cores.native_trace import TRACE, make_limbs, track_limbs, traced
from tools.emu import world as worlds
from tools.emu.protocol_emulator import BODIES
from machine.rig.links import NATIVE_URL

#: A body's limbs, started once, whichever of its buses is asked.
BODY_URL = NATIVE_URL + '?body=%s'

SOURCES = fakeboard.SHARED + [
    os.path.join(REPO, 'board', 'src', name)
    for name in ('board_pwm.c', 'board_pwm_dt.c', 'board_sync.c', 'board_adc.c',
                 'board_adc_burst.c', 'board_io.c', 'board_power.c',
                 'board_sto.c', 'board_angle.c', 'board_imu.c', 'board_imu_record.c', 'board_drive.c', 'board_ctrl.c',
                 'board_log.c')] + [
    os.path.join(REPO, 'board', 'native', name)
    for name in ('native.c', 'native_host.c', 'native_adc.c', 'native_io.c', 'native_a1335.c',
                 'native_bno085.c', 'native_body.c')] + [
    os.path.join(REPO, 'world', 'src', name)
    for name in ('world_heat.c', 'world_sto.c', 'world_parts.c', 'world_bno085.c')]

#: board/native first - its stm32h7xx.h, main.h and board_irq.h stand in for the part's - then
#: board/inc, whose board_hw.h the board layer takes over board/fake's.
INCLUDES = ([os.path.join(REPO, 'board', 'native'), os.path.join(REPO, 'board', 'inc')]
            + fakeboard.INCLUDES + [os.path.join(REPO, 'world', 'inc')])

#: A DMA stream holds a buffer's low 32 bits (board_angle.c): native_io.c restores the rest.
EXTRA = ('-Wno-pointer-to-int-cast',)

#: How often a limb's thread brings its boards' clocks up to the wall's, and the most it runs
#: under one hold of the lock an exchange waits behind, s: one C call, the interpreter let go.
#: A virtual second of one board runs in 48 ms with the drive on: the default 15.6 ms timer and
#: one 5 ms run a wake held it to a third of real time; a call a millisecond, each
#: waiting on a page's drawing for the interpreter, to 21 %.
PACE_S = 0.001
BURST_S = 0.05

#: How far the board's clock stands from the wall's with a core for its limb: a wake, a burst,
#: a scheduler's slice (Windows' 15.6 ms), s.
TRAIL_S = 0.02

#: The board's host deadman (BOARD_POWER_HOST_QUIET_MS), s: a host silent this long on its clock
#: has its holds dropped.
HOST_QUIET_S = 10.0

#: The least wall s a limb's load is measured over.
LOAD_S = 0.25

#: A limb's boards run to one time in steps of this, the world stepped between them, us.
LOCKSTEP_US = 1000

#: The host's ports on a board (fake_uart.c): USART3 the console, USART2 the RS485 bus.
CONSOLE_PORT = 0
BUS_PORT = 1

#: The handover's flag on the limb's last board: it closes the termination (boot.h).
TERMINATE = 0x01

#: The bus's silence between frames above 19 200 baud, us (modbus_rtu.c's t3.5).
T35_US = 1750

#: The front end's phase transfer and spread, LTspice's (tools/emu/afe_spice.py).
AFE_REPL = os.path.join(REPO, 'board', 'emu', 'coaxial_63100_afe.repl')
AFE_KEYS = ('PhaseVoltsPerAmp', 'PhaseZeroVolts', 'PhaseGainSigma', 'PhaseZeroSigmaVolts',
            'BusGainSigma')

_BUILT = {}
_COPIES = itertools.count()
LIMBS = {}
_LOCK = threading.RLock()
track_limbs(LIMBS)


def current():
    """Whether the native board and world shared libraries are already compiled for this tree."""
    if 'board' in _BUILT and 'world' in _BUILT:
        return True
    from machine.body import mechatronics
    b_name = ('native_board' if mechatronics.ROBOT == mechatronics.STOCK
              else 'native_board_' + mechatronics.cache_id())
    return (is_built(built(SOURCES), INCLUDES, b_name, EXTRA + tuple(FAST))
            and is_built(worlds.SOURCES, worlds.INCLUDES, 'native_world', FAST))


def ensure():
    """Ensure the native board and world shared libraries are built."""
    return libraries()


def libraries():
    """(the board's library, the world's), built at the first call for these sources."""
    with _LOCK:
        if not _BUILT:
            if find_cc() is None:
                raise RuntimeError('no C compiler for the native board')
            from tools.dev.census import alive
            for stale in glob.glob(os.path.join(OUT, 'native_copy_*')):
                owner = re.match(r'native_copy_(\d+)_', os.path.basename(stale))
                if owner and alive(int(owner.group(1))):
                    continue             # a live process's own: loaded, or copied and about to be
                try:
                    os.remove(stale)
                except OSError:
                    pass                 # a live process holds it
            from machine.body import mechatronics
            b_name = ('native_board' if mechatronics.ROBOT == mechatronics.STOCK
                      else 'native_board_' + mechatronics.cache_id())
            board = cached(built(SOURCES), INCLUDES, b_name, EXTRA + tuple(FAST))[0]
            world = cached(worlds.SOURCES, worlds.INCLUDES, 'native_world', FAST)[0]
            _BUILT['board'], _BUILT['world'] = board, world
        return _BUILT['board'], _BUILT['world']


def _copy(path):
    """A library loaded under a name of its own: its statics its own."""
    ext = os.path.splitext(path)[1]
    copy = os.path.join(OUT, 'native_copy_%d_%d%s' % (os.getpid(), next(_COPIES), ext))
    shutil.copyfile(path, copy)
    return ctypes.CDLL(copy)


def unload(lib):
    """Unload a copied `ctypes.CDLL` from `_copy` and remove its temporary shared library file."""
    import _ctypes
    path = getattr(lib, '_name', None)
    handle = getattr(lib, '_handle', None)
    if handle:
        try:
            if os.name == 'nt':
                _ctypes.FreeLibrary(handle)
            else:
                preload = os.environ.get('LD_PRELOAD', '')
                if ('ASAN_OPTIONS' not in os.environ and 'TSAN_OPTIONS' not in os.environ
                        and 'libasan' not in preload and 'libtsan' not in preload):
                    _ctypes.dlclose(handle)
        except OSError:
            pass
    if path and os.path.basename(path).startswith('native_copy_'):
        try:
            os.remove(path)
        except OSError:
            pass


@contextlib.contextmanager
def _fine_timer():
    """The desk's timer at 1 ms while it is held, where the desk is Windows's."""
    timer = getattr(ctypes, 'windll', None)
    if timer is not None:
        timer.winmm.timeBeginPeriod(1)
    try:
        yield
    finally:
        if timer is not None:
            timer.winmm.timeEndPeriod(1)


def afe_values():
    """The front end's transfer and spread from the repl the emulator loads: AFE_KEYS' order."""
    with open(AFE_REPL, encoding='utf-8') as f:
        text = f.read()
    values = []
    for key in AFE_KEYS:
        found = re.search(r'%s: ([0-9.eE+-]+)' % key, text)
        if found is None:
            raise RuntimeError('%s carries no %s - tools/emu/afe_spice.py writes it'
                               % (AFE_REPL, key))
        values.append(float(found.group(1)))
    return values


class Limb:
    """Boards on one bus - unit i at position i, the last closing the termination - over one
    world, a thread holding their clocks to the wall's in lockstep. `nodes` 0: one board, its
    console the host's port."""

    def __init__(self, nodes, world=None):
        self.console = not nodes
        board_path, world_path = libraries()
        self.world = None
        self.boards = []
        self._closed = False
        try:
            self.world = World(world, _copy(world_path)) if world else None
            self.mounting = worlds.mounted(self.world.spec if self.world else None)
            self.lock = threading.RLock()
            afe = afe_values()
            for unit in range(1, max(1, nodes) + 1):
                self.boards.append(Board(
                    _copy(board_path), afe, unit, self.world, unit - 1,
                    None if self.console else (unit, TERMINATE if unit == nodes else 0),
                    lock=self.lock))
            self.port = CONSOLE_PORT if self.console else BUS_PORT
            self.units = tuple(board.unit for board in self.boards)
            self._steps = (ctypes.c_void_p * len(self.boards))(*[b.run_to for b in self.boards])
            self._us = 0
            self._line = 0                 # the line's last activity, us of the limb's clock
            self._start = time.perf_counter()
            self._stop = threading.Event()
            self._wake = threading.Event()
            self._open = 0
            self._asked, self._load = (self._start, 0), 1.0
            self._thread = threading.Thread(target=self._pace, name='native limb', daemon=True)
            self._thread.start()
        except BaseException:
            for board in self.boards:
                unload(board.lib)
            if self.world is not None:
                unload(self.world.lib)
            raise

    def close(self, timeout=2.0):
        """Stop the pacer thread and unload temporary per-board and world shared libraries."""
        self._stop.set()
        self._wake.set()
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=timeout)
        if not self._thread.is_alive():
            with self.lock:
                if not self._closed:
                    self._closed = True
                    for board in self.boards:
                        unload(board.lib)
                    if self.world is not None:
                        unload(self.world.lib)

    def attach(self):
        """Mark one serial handle open on this limb and wake the real-time pacer if parked."""
        with self.lock:
            self._open += 1
            self._start = max(self._start, time.perf_counter() - self._us / 1e6 - 0.5 * HOST_QUIET_S)
        self._wake.set()

    def detach(self):
        """Release one serial handle on this limb."""
        with self.lock:
            self._open = max(0, self._open - 1)

    def _ensure_open(self):
        if self._closed:
            raise RuntimeError('native limb is closed')

    def seconds(self):
        """The limb's clock, s, at the wall's time: the boards run on to it first, as an exchange runs them (`send`) -
        a pace woken late, the host's core withheld a while, never read as the board's clock trailing the wall."""
        with self.lock:
            self._ensure_open()
            self._run_to(self._forgiven()[0])
            return self.boards[0].seconds()

    def trailing(self):
        """How far the boards' clock stands behind the wall's this moment, s, as the pace left it: none run on."""
        with self.lock:
            self._ensure_open()
            return time.perf_counter() - self._start - self._us / 1e6

    def load(self):
        """Wall s a board s since last measured, at least 1: the transport's time scale, as
        Renode's load is emulator://'s. A host too slow for the boards' haste stretches a reply's
        wait: CI's 3.12 runner heard silence from the dyno's board at haste 30."""
        wall = time.perf_counter()
        if wall - self._asked[0] >= LOAD_S:
            with self.lock:
                us = self._us
            (was, was_us), self._asked = self._asked, (wall, us)
            self._load = max(1.0, (wall - was) / max(1e-6 * (us - was_us), 1e-9))
        return self._load

    def heat_clock(self, haste):
        """Every board's heat on `haste` thermal s a virtual s, as the rig sets their
        observers (Coaxial63100._in_its_world)."""
        with self.lock:
            self._ensure_open()
            for board in self.boards:
                board.lib.native_haste(ctypes.c_double(haste))

    def room(self, ambient, air=1.0, capacity=1.0):
        """Every board's world in a room: its ambient, C, and its air path and capacity scaled,
        a situation's (coaxial.model.rooms)."""
        with self.lock:
            self._ensure_open()
            for board in self.boards:
                board.lib.native_room(ambient, air, capacity)

    def mount(self, app):
        """Every board's world's heat mounted in `app`, thermal_app_t's number."""
        with self.lock:
            self._ensure_open()
            for board in self.boards:
                board.lib.native_application(app)
        self.mounting = APPLICATIONS[app]

    def mounted(self):
        """What the limb's world has its boards mounted in now."""
        return self.mounting

    def world_drive(self, unit=1):
        return worlds.drive_params(self.world.spec if self.world else None, unit)

    def world_model(self, unit=1):
        return worlds.model_params(self.world.spec if self.world else None, unit)

    def airspeed(self, m_s):
        """Every board's frame flown through the air at `m_s`, m/s: their heat's truth in it."""
        with self.lock:
            self._ensure_open()
            for board in self.boards:
                board.lib.native_airspeed(m_s)

    def _check_unit(self, unit):
        if not 1 <= unit <= len(self.boards):
            raise IndexError('unit %d out of range 1..%d' % (unit, len(self.boards)))

    def drag(self, k_drag, torque, unit=1):
        """The unit's load in its world laid live: its drag, N m per (rad/s)^2, and a torque
        against its turning, N m - a page's propeller and its stage."""
        self._check_unit(unit)
        if self.world is not None:
            with self.lock:
                self._ensure_open()
                self.world.lib.emu_world_drag(unit - 1, k_drag, torque)

    def model(self, j=None, b=None, load=None, unit=1):
        """The unit's motor model parameters laid live: J, b, and load torque."""
        self._check_unit(unit)
        if self.world is not None:
            with self.lock:
                self._ensure_open()
                self.world.lib.emu_world_model(
                    unit - 1,
                    ctypes.c_float(float('nan') if j is None else float(j)),
                    ctypes.c_float(float('nan') if b is None else float(b)),
                    ctypes.c_float(float('nan') if load is None else float(load)))

    def model_reset(self, unit=1):
        """The unit's rotor back to rest at theta0."""
        self._check_unit(unit)
        if self.world is not None:
            with self.lock:
                self._ensure_open()
                self.world.lib.emu_plant_reset(unit - 1)

    def pilot(self, volts, hz=PILOT_HZ, noise=0.0):
        """The master's common-mode pilot on the bus, every board's STO chain on it: its
        amplifier's amplitude, V (0 none), and Hz; the far end's 100 kHz common mode, V."""
        with self.lock:
            self._ensure_open()
            for board in self.boards:
                board.lib.native_pilot(volts, hz, noise)

    def _run_to(self, us):
        """The boards on to `us` in lockstep, in one call."""
        if us > self._us:
            self.boards[0].lib.native_lockstep(self._steps, len(self.boards), self._us, us,
                                               LOCKSTEP_US)
            self._us = us

    def _forgiven(self):
        """(the wall's time on the limb's clock, us; the lag forgiven, us): a lag past half the host's quiet
        (HOST_QUIET_S) forgiven, the wall's epoch moved on by it (`send`). Under the lock."""
        past = int((time.perf_counter() - self._start) * 1e6) - self._us - int(0.5 * HOST_QUIET_S * 1e6)
        if past > 0:
            self._start += past / 1e6
        return int((time.perf_counter() - self._start) * 1e6), past

    def _caught_up(self, last, quiet_us):
        """The boards on to the wall's time, BURST_S at the most: (whether the pace may park, the host quiet past
        `quiet_us`, or None once closed; when the pace last ran, `last` where it is not traced)."""
        woke = time.perf_counter() if TRACE else 0.0
        with self.lock:
            if self._closed:
                return None, last
            held = time.perf_counter() if TRACE else 0.0
            wall = int((time.perf_counter() - self._start) * 1e6)
            if wall - self._us >= PACE_S * 1e6:
                self._run_to(min(wall, self._us + int(BURST_S * 1e6)))
            park = self._open <= 0 and (self._us - self._line) > quiet_us
            if park:
                self._wake.clear()
        if TRACE:
            ran = time.perf_counter()
            if max(woke - last, held - woke, ran - held) > BURST_S:
                traced('pace', gap_s=round(woke - last, 3), lock_s=round(held - woke, 3),
                       run_s=round(ran - held, 3), board_s=self._us / 1e6)
            last = ran
        return park, last

    def _pace(self):
        """The boards' clocks held to the wall's, a lockstep at a time; parked once closed past deadman."""
        with contextlib.ExitStack() as timer:
            timer.enter_context(_fine_timer())
            last = time.perf_counter()
            quiet_us = int((HOST_QUIET_S + 1.0) * 1e6)
            while not self._stop.wait(PACE_S):
                park, last = self._caught_up(last, quiet_us)
                if park is None:
                    return
                if park:
                    timer.close()
                    while not self._stop.is_set() and not self._wake.wait(0.25):
                        pass
                    if self._stop.is_set():
                        return
                    timer.enter_context(_fine_timer())
                    last = time.perf_counter()

    def send(self, data):
        """`data` onto the limb's port at the line's pace, every board hearing it, the wall
        waited for the line's time. The frame starts at the wall's time and, as the bus's one
        adapter, no sooner than t3.5 in board time after the line's last activity: the
        addressed board closes a frame at once, the others after t3.5. A board further behind
        the wall than half its host's quiet (HOST_QUIET_S) - a host too slow to run it in real
        time - runs that half and is forgiven the rest, the wall's epoch moved on by it: run at
        half the wall's pace or better, two of the host's frames a few ms apart never stand its
        quiet apart on the board's clock (on the N2 runner a 16 s lag ran through took 16 s, the
        request after the reply found it 16 s behind again, and the board's deadman dropped the
        host's hold on the AFE rail between them)."""
        asked = time.perf_counter() if TRACE else 0.0
        with self.lock:
            self._ensure_open()
            held, was = time.perf_counter() if TRACE else 0.0, self._us
            wall, past = self._forgiven()
            start = max(wall, self._line + T35_US)
            self._run_to(start)
            if TRACE:
                ran = time.perf_counter()
                if past > 0 or max(held - asked, ran - held, (start - was) / 1e6) > BURST_S:
                    traced('send', lock_s=round(held - asked, 3), run_s=round(ran - held, 3), board_s=was / 1e6,
                           caught_s=(start - was) / 1e6, forgiven_s=max(past, 0) / 1e6, bytes=len(data))
            for byte in data:
                for board in self.boards:
                    board.lib.fake_hear(self.port, byte)
            self._us = max(self._us, int(max(board.seconds() for board in self.boards) * 1e6))
            self._line = self._us
            ahead = self._us / 1e6 - (time.perf_counter() - self._start)
        self._wake.set()
        if ahead > 0.0:
            time.sleep(ahead)

    def take(self):
        """What the boards said on the limb's port since the last take, the line's activity
        stamped at the limb's clock."""
        with self.lock:
            self._ensure_open()
            said = b''.join(board.said(self.port) for board in self.boards)
            if said:
                self._line = self._us
            return said

    def angle(self, unit, degrees):
        """The unit's magnet put at `degrees`, the plant's no longer: a test, a script."""
        self._check_unit(unit)
        with self.lock:
            self._ensure_open()
            self.boards[unit - 1].lib.native_angle(degrees)

    def imu(self, unit, readings):
        """The unit's BNO085 reads `readings` - accel xyz m/s^2, gyro xyz rad/s, mag xyz uT,
        quaternion i j k real - in place of its tumble: a SIL's body."""
        self._check_unit(unit)
        vals = tuple(readings)
        if len(vals) < 13:
            raise ValueError('imu expects 13 readings, got %d' % len(vals))
        with self.lock:
            self._ensure_open()
            self.boards[unit - 1].lib.native_imu((ctypes.c_double * 13)(*vals[:13]))


def limb_for(url):
    """The limb a URL names, powered at its first open in the process: a body's, its first
    without `bus`; a bus of `nodes`; else one board on `world` (bench unless named, none by
    `world=none`)."""
    q = urllib.parse.parse_qs(urllib.parse.urlsplit(url).query)
    with _LOCK:
        if 'body' in q:
            from coaxial.simulated.link import bus_nodes

            kind = q['body'][0]
            key = BODY_URL % kind
            if key not in LIMBS:
                LIMBS[key] = make_limbs(BODIES[kind].items(),
                                         lambda n, w: Limb(len(bus_nodes(n)), w))
            limbs = LIMBS[key]
            return limbs[q.get('bus', [sorted(limbs)[0]])[0]]
        if url not in LIMBS:
            nodes = int(q.get('nodes', ['0'])[0])
            world = q.get('world', [None if nodes else 'bench'])[0]
            LIMBS[url] = Limb(nodes, None if world == 'none' else world)
        return LIMBS[url]


def opened(url):
    """Whether this process has laid the limb `url` names (`limb_for`), asked without waiting on one being laid -
    its libraries building held the terminal's way out 33 s on a board nothing had opened."""
    q = urllib.parse.parse_qs(urllib.parse.urlsplit(url).query)
    return (BODY_URL % q['body'][0] if 'body' in q else url) in LIMBS


if 'tools.cores' not in serial.protocol_handler_packages:
    serial.protocol_handler_packages.append('tools.cores')
