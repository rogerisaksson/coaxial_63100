"""`emulator://` as pyserial opens it: the image on Renode, started on first open, stopped at exit.

    Coaxial63100(port='emulator://').open()                  # one board, its console
    Coaxial63100(port='emulator://?nodes=4', unit=3).open()  # a limb: the bus, a unit on it
    Coaxial63100(port='emulator://?nodes=1&first=3', unit=3).open()  # unit 3, a Renode of its own
    Coaxial63100(port='emulator://?world=quad&nodes=4').open()  # on the quad's rotors
    Coaxial63100(port='emulator://?mips=475').open()         # the part's speed throughout
    Coaxial63100(port='emulator://?mpu=1').open()            # the image's MPU on, a 7th the speed
    Coaxial63100(port='emulator://?body=humanoid&bus=LL', unit=2).open()  # the left knee
    Coaxial63100(port='emulator://?nodes=1&boot=1').open()   # blank: the host loads its build
    Coaxial63100(port='emulator://?nodes=4&ber=1e-7').open() # a bit flipped at that rate each way
    .\\system_terminal.ps1 --port emulator://

One emulator per URL a process (tools.emu.emulator); every open of the URL is a connection
to it, its `time_scale` Renode's load on the open and the Transport's, its `units` what a scan
probes, `console` False on a limb's bus. COAXIAL_ELF picks the image.
"""
import atexit
from contextlib import suppress
import random
import urllib.parse

import serial
from serial.serialutil import SerialBase

from machine.rig.links import EMULATOR_URL
from tools.emu import world as worlds
import threading
from typing import Any

from tools.emu.body import Body
from tools.emu.emulator import FAITHFUL_MIPS, IDLE_MIPS, Emulator, Limb

#: A body's limbs, started once, whichever of its buses is asked.
BODY_URL = EMULATOR_URL + '?body=%s'

RUNNING = {}
RUNNING_LOCK = threading.RLock()
#: How far a start is told to be, of 1: its Renodes about to be laid, laid one by one from here, and answering one by one
#: from here; and what all of them laid, or all answering, add.
LAYING, LAID, ANSWERING, ADDED = 0.02, 0.05, 0.55, 0.4

#: A body's buses and the world each limb turns: the stand-in's fleet (coaxial.simulated.link)
#: emulated, a Renode process a limb.
BODIES = {'humanoid': {'AX': 'humanoid_axis', 'LA': 'humanoid_arm', 'LL': 'humanoid_leg',
                       'RA': 'humanoid_arm', 'RL': 'humanoid_leg'}}


def _query(url):
    return urllib.parse.parse_qs(urllib.parse.urlsplit(url).query)


def buses(url):
    """[(a bus's URL, what it serves)] for a body's URL, else None: the session's segments."""
    from coaxial.simulated.link import SIMULATED_BUSES

    query = _query(url)
    if 'body' not in query or 'bus' in query:
        return None
    return [('%s&bus=%s' % (url, name), SIMULATED_BUSES[name][0])
            for name in sorted(BODIES[query['body'][0]])]


def _body(url, query):
    """The limb a body's URL names, its first without `bus`: the body started once."""
    from coaxial.simulated.link import bus_nodes

    kind = query['body'][0]
    key = BODY_URL % kind
    with RUNNING_LOCK:
        if key not in RUNNING:
            mips = int(query['mips'][0]) if 'mips' in query else FAITHFUL_MIPS
            body = Body({name: len(bus_nodes(name)) for name in BODIES[kind]}, worlds=BODIES[kind],
                        mips=mips, mpu=_mpu(query)).start()
            atexit.register(body.stop)
            RUNNING[key] = body
        body = RUNNING[key]
    _note_renodes()
    return body.limbs[query.get('bus', [sorted(body.limbs)[0]])[0]]


def _mpu(query):
    return query.get('mpu', ['0'])[0] not in ('0', '')


def running(url):
    """Whether this process runs the emulator `url` names (a body's, its body's): none started, none to sweep."""
    query = _query(url)
    key = BODY_URL % query['body'][0] if 'body' in query else url
    with RUNNING_LOCK:
        return key in RUNNING


def _emulators_of(entry):
    """Expand a registered `RUNNING` entry (`Body` or single `Emulator`) into its underlying Renode emulators."""
    return tuple(entry.limbs.values()) if isinstance(entry, Body) else (entry,)


def live_pids():
    """Frozenset of live OS PIDs for Renode processes managed in this process."""
    with RUNNING_LOCK:
        return frozenset(proc.pid for entry in RUNNING.values() for emu in _emulators_of(entry)
                         if (proc := getattr(emu, 'process', None)) is not None and proc.poll() is None)


def _note_renodes():
    """Invalidate the UI's cached Renode count when the managed process table changes."""
    with suppress(ImportError):
        from terminal.ui import renodes
        renodes.invalidate()


def running_count():
    """How many live Renode emulators this process runs (flattening multi-limb Body instances)."""
    with RUNNING_LOCK:
        return sum(1 for entry in RUNNING.values() for emu in _emulators_of(entry)
                   if (proc := getattr(emu, 'process', None)) is None or proc.poll() is None)


def _stop_emulators(emulators, told=None, span=(0.0, 1.0)):
    """Stop `emulators` in parallel, emitting monotonic `K OF N RENODE STOPPED` progress across `span`."""
    total = len(emulators)
    if not total:
        return
    from concurrent.futures import ThreadPoolExecutor
    lo, hi = span
    lock, done = threading.Lock(), [0]

    def _halt(emu):
        try:
            emu.stop()
        finally:
            with lock:
                done[0] += 1
                if told is not None:
                    told(lo + (hi - lo) * done[0] / total, '%d OF %d RENODE STOPPED' % (done[0], total))

    with ThreadPoolExecutor(max_workers=total) as pool:
        for future in [pool.submit(_halt, emu) for emu in emulators]:
            future.result()
    _note_renodes()


def release_urls(urls, told=None, span=(0.0, 1.0)):
    """Stop every emulator running for unique `urls` in parallel, reporting progress across `span`."""
    unique = tuple(dict.fromkeys(urls))
    with RUNNING_LOCK:
        entries = [emu for url in unique if (emu := RUNNING.pop(url, None)) is not None]
    _note_renodes()
    emulators = [emu for entry in entries for emu in _emulators_of(entry)]
    if emulators:
        _stop_emulators(emulators, told=told, span=span)
    elif unique and told is not None:
        told(span[1], '%d OF %d RENODE STOPPED' % (len(unique), len(unique)))


def release_all(told=None):
    """Every emulator this process runs stopped in parallel, each step `told` (`K OF N RENODE STOPPED`)."""
    with RUNNING_LOCK:
        entries = list(RUNNING.values())
        RUNNING.clear()
    _note_renodes()
    emulators = [emu for entry in entries for emu in _emulators_of(entry)]
    _stop_emulators(emulators, told=told, span=(0.0, 1.0))


def release(url):
    """The URL's emulator stopped, if one runs."""
    with RUNNING_LOCK:
        emu = RUNNING.pop(url, None)
    if emu is not None:
        _note_renodes()
        emu.stop()


def _made(url):
    """The emulator a (not a body's) URL names, made, not started."""
    query = _query(url)
    nodes = int(query.get('nodes', ['0'])[0])
    # One board turns the bench unless a world is named - `world=none` for none.
    world = query.get('world', [None if nodes else 'bench'])[0]
    world = None if world == 'none' else world
    # A speed named is the core's throughout; else it follows the drive.
    fixed = int(query['mips'][0]) if 'mips' in query else None
    pace: dict[str, Any] = {'mips': fixed or FAITHFUL_MIPS, 'idle_mips': None if fixed else IDLE_MIPS}
    baud = int(query['baud'][0]) if 'baud' in query else None
    boot = query.get('boot', ['0'])[0] not in ('0', '')
    # The unit the limb's first node answers as: a craft's board a Renode of its own, its own unit.
    first = int(query.get('first', ['1'])[0])
    cores = int(query['cores'][0]) if 'cores' in query else None
    return (Limb(nodes, world=world, baud=baud, boot=boot, mpu=_mpu(query), first=first, cores=cores, **pace)
            if nodes else Emulator(world=world, boot=boot, mpu=_mpu(query), cores=cores, **pace))


def emulator_for(url):
    """The running emulator a URL names, started if it is not yet."""
    query = _query(url)
    if 'body' in query:
        return _body(url, query)
    with RUNNING_LOCK:
        if url not in RUNNING:
            emu = _made(url).start()
            atexit.register(emu.stop)
            RUNNING[url] = emu
        got = RUNNING[url]
    _note_renodes()
    return got


def _abreast(emus, call, told, share, words):
    """`call` on each of `emus` at once, a thread each, all waited on; `told` (share, words) as each is done, from
    `share` on."""
    from concurrent.futures import ThreadPoolExecutor
    lock, done = threading.Lock(), [0]

    def step(emu):
        call(emu)
        with lock:
            done[0] += 1
            told(share + ADDED * done[0] / len(emus), words % (done[0], len(emus)))
    with ThreadPoolExecutor(max_workers=len(emus)) as pool:
        for future in [pool.submit(step, emu) for emu in emus]:
            future.result()


def started(urls, told=None):
    """The emulators `urls` name - not a body's - each laid in reset side by side (`Emulator.laid`), then all
    released at once on this one command (`Emulator.released`, a Renode's `start` after another's) and waited on
    till each answers: their parts from one instant, not each as its own Renode came up. Each step `told` (share,
    words) as it goes. Those running already left as they run; one that would not come up stops the rest it laid
    and is raised."""
    from tools.emu import world as worlds
    told = told or (lambda _share, _words: None)
    with RUNNING_LOCK:
        made = {url: _made(url) for url in dict.fromkeys(urls) if url not in RUNNING}
        if not made:
            return [RUNNING[url] for url in urls]
        emus = list(made.values())
        told(LAYING, 'LAYING %d RENODE: %d STM32H753' % (len(emus), sum(getattr(emu, 'nodes', 1) for emu in emus)))
        worlds.library()   # the world core built once before they lay, as a body's limbs (`Body.start`)
        try:
            _abreast(emus, lambda emu: emu.laid(), told, LAID, '%d OF %d RENODE LAID IN RESET')
            for emu in emus:
                emu.released()
            told(0.5, 'RELEASED %d RENODE TOGETHER' % len(emus))
            _abreast(emus, lambda emu: emu.answered(), told, ANSWERING, '%d OF %d RENODE ANSWERING')
        except BaseException:
            for emu in emus:
                emu.stop()
            raise
        for url, emu in made.items():
            atexit.register(emu.stop)
            RUNNING[url] = emu
        _note_renodes()
        return [RUNNING[url] for url in urls]


class Serial(SerialBase):
    """A connection to the emulated board's console, or to a limb's bus, through a line flipping a
    bit at the URL's `ber` each way (`flipped`), the next `burst` writes corrupted (a test's)."""

    #: The gap that ends a reply, s: the emulated UART sends one whole, a burst on the socket.
    quiet_time = 0.005
    #: HostLine (UART_Line.cs) paces t3.5 between frames on the virtual clock.
    paces_gap = True

    def open(self):
        if self.port is None:
            raise serial.SerialException('no URL to open')
        try:
            emu = emulator_for(self.port)
        except RuntimeError as exc:           # no Renode, no image: said as a port that fails
            raise serial.SerialException(str(exc)) from exc
        self._inner = serial.serial_for_url(emu.url, self.baudrate, timeout=self.timeout)
        try:
            self.ber, self.burst, self._draw = float(_query(self.port).get('ber', ['0'])[0]), 0, random.Random(1)
            self.time_scale = emu.load()
            self.time_scale_source = emu.load
            self.virtual_seconds = emu.virtual_seconds
            self.heat_clock = emu.heat_clock
            self.room = emu.room
            self.mount, self.mounted = emu.mount, emu.mounted()
            self.world_drive = emu.world_drive
            self.world_model = lambda unit=1, w=emu.world: worlds.model_params(w, unit)
            self.drag = emu.drag
            self.model = emu.model
            self.model_reset = getattr(emu, 'model_reset', None)
            self.pilot = emu.pilot
            self.units = emu.units
            self.console = not isinstance(emu, Limb)
            self._emu = emu
            self.is_open = True
            self._rate()
        except BaseException:
            self.is_open = False
            try:
                self._inner.close()
            except OSError:
                pass
            raise

    def close(self):
        if self.is_open:
            try:
                self._inner.close()
            except OSError:   # finalized with the interpreter, the socket's grace sleep has no handle
                pass
        self.is_open = False

    def _reconfigure_port(self, force_update=False):
        if self.is_open:
            self._inner.timeout = self.timeout
            self._rate()

    def _rate(self):
        """A limb's adapter at this port's rate, as a USB-RS485 adapter takes its port's: the
        transceivers decode by it."""
        if isinstance(self._emu, Limb):
            self._emu.bus_rate(self.baudrate)

    def from_url(self, url):
        return url

    @property
    def in_waiting(self):
        return self._inner.in_waiting

    def read(self, size=1):
        return self.flipped(self._inner.read(size))

    def write(self, data):
        self.burst, forced = max(0, self.burst - 1), self.burst > 0
        return self._inner.write(self.flipped(data, forced))

    def flipped(self, data, forced=False):
        """`data` as the line carries it: a bit flipped with the chance `ber` gives its 10 bits a
        character, or `forced`."""
        data = bytes(data)
        if data and (forced or self._draw.random() < 1.0 - (1.0 - self.ber) ** (10 * len(data))):
            bit = self._draw.randrange(8 * len(data))
            data = data[:bit >> 3] + bytes((data[bit >> 3] ^ 1 << (bit & 7),)) + data[(bit >> 3) + 1:]
        return data

    def flush(self):
        self._inner.flush()

    def reset_input_buffer(self):
        self._inner.reset_input_buffer()

    def reset_output_buffer(self):
        self._inner.reset_output_buffer()
