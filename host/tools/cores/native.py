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
from tools.cores.native_trace import TRACE, make_limbs, track_limbs, traced
from tools.emu import world as worlds
from tools.emu.protocol_emulator import BODIES

SOURCES = fakeboard.SOURCES + [
    os.path.join(REPO, 'board', 'src', name)
    for name in ('board_pwm.c', 'board_sync.c', 'board_adc.c', 'board_io.c', 'board_power.c',
                 'board_sto.c', 'board_angle.c', 'board_imu.c', 'board_drive.c', 'board_ctrl.c',
                 'board_log.c')] + [
    os.path.join(REPO, 'board', 'native', name)
    for name in ('native.c', 'native_io.c', 'native_a1335.c', 'native_bno085.c')] + [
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

#: A board's seed, its unit beside: tools.emu seeds each node's front end from its UID.
SEED = 0x63100000

_BUILT = {}
_COPIES = itertools.count()
_LIMBS = {}
_LOCK = threading.RLock()
track_limbs(_LIMBS)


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
    return _libraries()


def _libraries():
    """(the board's library, the world's), built at the first call for these sources."""
    with _LOCK:
        if not _BUILT:
            if find_cc() is None:
                raise RuntimeError('no C compiler for the native board')
            for stale in glob.glob(os.path.join(OUT, 'native_copy_*')):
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


class World:
    """A limb's world (board/emu/worlds): the world core's library, a copy a limb, its nodes
    the limb's motors."""

    def __init__(self, name):
        self.spec = worlds.load(name)
        lib = self.lib = _copy(_libraries()[1])
        for call in ('emu_world_body', 'emu_world_load', 'emu_plant_attach', 'emu_world_motor',
                     'emu_world_drag', 'emu_world_model', 'emu_plant_reset'):
            getattr(lib, call).restype = None
        lib.emu_world_drag.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.c_float]
        lib.emu_world_model.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_float]
        lib.emu_plant_reset.argtypes = [ctypes.c_int]
        nodes = self.spec['nodes']
        body = self.spec.get('body', {})
        lib.emu_world_reset(len(nodes))
        lib.emu_world_body(worlds.BODIES[body.get('kind', 'ground')],
                           *[ctypes.c_float(v) for v in worlds._values(body, worlds.BODY)])
        for node, spec in enumerate(nodes):
            load = spec.get('load', {})
            lib.emu_world_load(node, worlds.LOADS[load.get('kind', 'free')],
                               *[ctypes.c_float(v) for v in worlds._values(load, worlds.LOAD)])
            lib.emu_plant_attach(node, *[ctypes.c_float(v) for v in worlds._motor(
                spec['motor'], self.spec.get('link'))])
        self.step = ctypes.cast(lib.emu_plant_step, ctypes.c_void_p).value
        self.shaft = ctypes.cast(lib.emu_plant_state, ctypes.c_void_p).value

    def pole_pairs(self, node):
        return worlds._motor(self.spec['nodes'][node]['motor'])[4]


class Board:
    """One board powered on: a copy of the library, on its world's `node` if it has one."""

    def __init__(self, unit, world=None, node=0, hand=None):
        """`hand`: (position, flags) as a bootloader leaves them, else none left."""
        lib = self.lib = _copy(_libraries()[0])
        lib.fake_hear.argtypes = [ctypes.c_uint8, ctypes.c_uint8]
        lib.fake_said.restype = ctypes.c_uint16
        lib.fake_said.argtypes = [ctypes.c_uint8, ctypes.POINTER(ctypes.c_uint8), ctypes.c_uint16]
        lib.native_run.argtypes = [ctypes.c_uint32]
        lib.native_run_to.argtypes = [ctypes.c_uint64]
        lib.native_lockstep.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_int,
                                        ctypes.c_uint64, ctypes.c_uint64, ctypes.c_uint64]
        lib.native_lockstep.restype = None
        lib.native_seconds.restype = ctypes.c_double
        lib.native_shaft_degrees.restype = ctypes.c_double
        lib.native_afe.argtypes = [ctypes.c_double] * 5 + [ctypes.c_uint32]
        lib.native_world.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int,
                                     ctypes.c_double]
        lib.native_hand.argtypes = [ctypes.c_uint8] * 3
        lib.native_angle.argtypes = [ctypes.c_double]
        lib.native_imu.argtypes = [ctypes.POINTER(ctypes.c_double)]
        lib.native_pilot.argtypes = [ctypes.c_double] * 3
        lib.native_link.argtypes = [ctypes.c_double]
        lib.native_room.argtypes = [ctypes.c_double] * 3
        lib.native_airspeed.argtypes = [ctypes.c_double]
        if hand is not None:
            lib.native_hand(unit, *hand)
        lib.native_open()
        lib.native_afe(*afe_values(), SEED | unit)
        lib.native_link((world.spec if world else {}).get('link', worlds.LINK_VOLTS))
        if world is not None:
            lib.native_application(APPLICATIONS.index(worlds.mounted(world.spec)))
        if world is not None and node < len(world.spec['nodes']):
            lib.native_world(world.step, world.shaft, node, world.pole_pairs(node))
        self.unit = unit
        self.run_to = ctypes.cast(lib.native_run_to, ctypes.c_void_p).value
        self._out = (ctypes.c_uint8 * fakeboard.ANSWER)()

    def said(self, port):
        """What the board sent on `port` since the last call."""
        n = self.lib.fake_said(port, self._out, fakeboard.ANSWER)
        return bytes(self._out[:n])

    def seconds(self):
        return self.lib.native_seconds()

    def temperatures(self):
        """The world's NTC element, MCU die and A1335 die under this board, C."""
        out = (ctypes.c_double * 3)()
        self.lib.native_temperatures(out)
        return tuple(out)

    def nodes(self):
        """The world's thermal nodes under this board, C, thermal.h's order."""
        out = (ctypes.c_double * 20)()
        self.lib.native_nodes(out)
        return tuple(out)

    def squares(self):
        """Each leg's mean square in the world since the last call, A^2."""
        out = (ctypes.c_double * 4)()
        self.lib.native_squares(out)
        return tuple(sq / out[3] for sq in out[:3]) if out[3] > 0.0 else (0.0, 0.0, 0.0)


class Limb:
    """Boards on one bus - unit i at position i, the last closing the termination - over one
    world, a thread holding their clocks to the wall's in lockstep. `nodes` 0: one board, its
    console the host's port."""

    def __init__(self, nodes, world=None):
        self.console = not nodes
        self.world = World(world) if world else None
        self.mounting = worlds.mounted(self.world.spec if self.world else None)
        self.boards = [Board(unit, self.world, unit - 1,
                             None if self.console else (unit, TERMINATE if unit == nodes else 0))
                       for unit in range(1, max(1, nodes) + 1)]
        self.port = CONSOLE_PORT if self.console else BUS_PORT
        self.units = tuple(board.unit for board in self.boards)
        self._steps = (ctypes.c_void_p * len(self.boards))(*[b.run_to for b in self.boards])
        self.lock = threading.Lock()
        self._us = 0
        self._line = 0                 # the line's last activity, us of the limb's clock
        self._start = time.monotonic()
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._open = 0
        self._asked, self._load = (self._start, 0), 1.0
        self._thread = threading.Thread(target=self._pace, name='native limb', daemon=True)
        self._thread.start()

    def attach(self):
        """Mark one serial handle open on this limb and wake the real-time pacer if parked."""
        with self.lock:
            self._open += 1
            self._start = max(self._start, time.monotonic() - self._us / 1e6 - 0.5 * HOST_QUIET_S)
        self._wake.set()

    def detach(self):
        """Release one serial handle on this limb."""
        with self.lock:
            self._open = max(0, self._open - 1)

    def seconds(self):
        """The limb's clock, s."""
        return self.boards[0].seconds()

    def load(self):
        """Wall s a board s since last measured, at least 1: the transport's time scale, as
        Renode's load is emulator://'s. A host too slow for the boards' haste stretches a reply's
        wait: CI's 3.12 runner heard silence from the dyno's board at haste 30."""
        wall = time.monotonic()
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
            for board in self.boards:
                board.lib.native_haste(ctypes.c_double(haste))

    def room(self, ambient, air=1.0, capacity=1.0):
        """Every board's world in a room: its ambient, C, and its air path and capacity scaled,
        a situation's (coaxial.model.rooms)."""
        with self.lock:
            for board in self.boards:
                board.lib.native_room(ambient, air, capacity)

    def mount(self, app):
        """Every board's world's heat mounted in `app`, thermal_app_t's number."""
        with self.lock:
            for board in self.boards:
                board.lib.native_application(app)
        self.mounting = APPLICATIONS[app]

    def mounted(self):
        """What the limb's world has its boards mounted in now."""
        return self.mounting

    def world_drive(self, unit=1):
        return worlds.drive_params(self.world.spec if self.world else None, unit)

    def airspeed(self, m_s):
        """Every board's frame flown through the air at `m_s`, m/s: their heat's truth in it."""
        with self.lock:
            for board in self.boards:
                board.lib.native_airspeed(m_s)

    def drag(self, k_drag, torque, unit=1):
        """The unit's load in its world laid live: its drag, N m per (rad/s)^2, and a torque
        against its turning, N m - a page's propeller and its stage."""
        if self.world is not None:
            with self.lock:
                self.world.lib.emu_world_drag(unit - 1, k_drag, torque)

    def model(self, j=None, b=None, load=None, unit=1):
        """The unit's motor model parameters laid live: J, b, and load torque."""
        if self.world is not None:
            with self.lock:
                self.world.lib.emu_world_model(
                    unit - 1,
                    ctypes.c_float(float('nan') if j is None else float(j)),
                    ctypes.c_float(float('nan') if b is None else float(b)),
                    ctypes.c_float(float('nan') if load is None else float(load)))

    def model_reset(self, unit=1):
        """The unit's rotor back to rest at theta0."""
        if self.world is not None:
            with self.lock:
                self.world.lib.emu_plant_reset(unit - 1)

    def pilot(self, volts, hz=PILOT_HZ, noise=0.0):
        """The master's common-mode pilot on the bus, every board's STO chain on it: its
        amplifier's amplitude, V (0 none), and Hz; the far end's 100 kHz common mode, V."""
        with self.lock:
            for board in self.boards:
                board.lib.native_pilot(volts, hz, noise)

    def _run_to(self, us):
        """The boards on to `us` in lockstep, in one call."""
        if us > self._us:
            self.boards[0].lib.native_lockstep(self._steps, len(self.boards), self._us, us,
                                               LOCKSTEP_US)
            self._us = us

    def _pace(self):
        """The boards' clocks held to the wall's, a lockstep at a time; parked once closed past deadman."""
        timer = getattr(ctypes, 'windll', None)
        period_on = False
        if timer is not None:
            timer.winmm.timeBeginPeriod(1)
            period_on = True
        try:
            last = time.monotonic()
            quiet_us = int((HOST_QUIET_S + 1.0) * 1e6)
            while not self._stop.wait(PACE_S):
                park = False
                woke = time.monotonic() if TRACE else 0.0
                with self.lock:
                    held = time.monotonic() if TRACE else 0.0
                    wall = int((time.monotonic() - self._start) * 1e6)
                    if wall - self._us >= PACE_S * 1e6:
                        self._run_to(min(wall, self._us + int(BURST_S * 1e6)))
                    if self._open <= 0 and (self._us - self._line) > quiet_us:
                        park = True
                        self._wake.clear()
                if TRACE:
                    ran = time.monotonic()
                    if max(woke - last, held - woke, ran - held) > BURST_S:
                        traced('pace', gap_s=round(woke - last, 3), lock_s=round(held - woke, 3),
                               run_s=round(ran - held, 3), board_s=self._us / 1e6)
                    last = ran
                if park:
                    if period_on and timer is not None:
                        timer.winmm.timeEndPeriod(1)
                        period_on = False
                    while not self._stop.is_set() and not self._wake.wait(0.25):
                        pass
                    if self._stop.is_set():
                        return
                    if not period_on and timer is not None:
                        timer.winmm.timeBeginPeriod(1)
                        period_on = True
                    last = time.monotonic()
        finally:
            if period_on and timer is not None:
                timer.winmm.timeEndPeriod(1)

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
        asked = time.monotonic() if TRACE else 0.0
        with self.lock:
            held, was = time.monotonic() if TRACE else 0.0, self._us
            past = int((time.monotonic() - self._start) * 1e6) - self._us - int(0.5 * HOST_QUIET_S * 1e6)
            if past > 0:
                self._start += past / 1e6
            start = max(int((time.monotonic() - self._start) * 1e6), self._line + T35_US)
            self._run_to(start)
            if TRACE:
                ran = time.monotonic()
                if past > 0 or max(held - asked, ran - held, (start - was) / 1e6) > BURST_S:
                    traced('send', lock_s=round(held - asked, 3), run_s=round(ran - held, 3), board_s=was / 1e6,
                           caught_s=(start - was) / 1e6, forgiven_s=max(past, 0) / 1e6, bytes=len(data))
            for byte in data:
                for board in self.boards:
                    board.lib.fake_hear(self.port, byte)
            self._us = max(self._us, int(max(board.seconds() for board in self.boards) * 1e6))
            self._line = self._us
            ahead = self._us / 1e6 - (time.monotonic() - self._start)
        self._wake.set()
        if ahead > 0.0:
            time.sleep(ahead)

    def take(self):
        """What the boards said on the limb's port since the last take, the line's activity
        stamped at the limb's clock."""
        with self.lock:
            said = b''.join(board.said(self.port) for board in self.boards)
            if said:
                self._line = self._us
            return said

    def angle(self, unit, degrees):
        """The unit's magnet put at `degrees`, the plant's no longer: a test, a script."""
        with self.lock:
            self.boards[unit - 1].lib.native_angle(degrees)

    def imu(self, unit, readings):
        """The unit's BNO085 reads `readings` - accel xyz m/s^2, gyro xyz rad/s, mag xyz uT,
        quaternion i j k real - in place of its tumble: a SIL's body."""
        with self.lock:
            self.boards[unit - 1].lib.native_imu((ctypes.c_double * 13)(*readings))


def limb_for(url):
    """The limb a URL names, powered at its first open in the process: a body's, its first
    without `bus`; a bus of `nodes`; else one board on `world` (bench unless named, none by
    `world=none`)."""
    q = urllib.parse.parse_qs(urllib.parse.urlsplit(url).query)
    with _LOCK:
        if 'body' in q:
            from coaxial.simulated.link import bus_nodes

            kind = q['body'][0]
            key = 'native://?body=%s' % kind
            if key not in _LIMBS:
                _LIMBS[key] = make_limbs(BODIES[kind].items(),
                                         lambda n, w: Limb(len(bus_nodes(n)), w))
            limbs = _LIMBS[key]
            return limbs[q.get('bus', [sorted(limbs)[0]])[0]]
        if url not in _LIMBS:
            nodes = int(q.get('nodes', ['0'])[0])
            world = q.get('world', [None if nodes else 'bench'])[0]
            _LIMBS[url] = Limb(nodes, None if world == 'none' else world)
        return _LIMBS[url]


def opened(url):
    """Whether this process has laid the limb `url` names (`limb_for`), asked without waiting on one being laid -
    its libraries building held the terminal's way out 33 s on a board nothing had opened."""
    q = urllib.parse.parse_qs(urllib.parse.urlsplit(url).query)
    return ('native://?body=%s' % q['body'][0] if 'body' in q else url) in _LIMBS


if 'tools.cores' not in serial.protocol_handler_packages:
    serial.protocol_handler_packages.append('tools.cores')
