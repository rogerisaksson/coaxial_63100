#!/usr/bin/env python3
"""The board's MCU emulated on Renode, its console a `frames://` port the library opens.

Each write to it a frame, its length ahead of it (protocol_frames.py).

The application's ELF on Renode's STM32H753 as board/emu describes the board; a limb is N of
them on one RS485 bus, the host's adapter on it.

    python tools/emu/emulator.py                  # until Ctrl+C; prints the URL
    python tools/emu/emulator.py --elf build/Release/coaxial_63100.elf
    python tools/emu/emulator.py --nodes 4        # a limb: the bus's URL, then each console

    with Emulator() as emu:
        rig = Coaxial63100(port=emu.url, own_image=False).open()
    with Limb(4) as limb:
        rig = Coaxial63100(port=limb.url, unit=3, own_image=False).open()

Renode: $RENODE, `renode` on PATH, or the newest portable build under
%LOCALAPPDATA%/renode (setup: docs/architecture/electronics.md).
"""
import argparse
import os
import sys
import threading

import serial

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.rig import links
from coaxial.simulated.sto import PILOT_HZ
from tools.emu import emu_monitor as _mon, models, protocol_frames as frames, warm, world as worlds
from tools.emu.probes import RUN_LOG, RUN_SCRIPT, Cored, free_port, swept, untied

#: A board's console on this host, by its port.
FRAMES = 'frames://' + links.LOOPBACK + ':%d'

# frames://, the URL every emulator here hands out.
if 'tools.emu' not in serial.protocol_handler_packages:
    serial.protocol_handler_packages.append('tools.emu')

BOOT_BAUD, find_renode = _mon.BOOT_BAUD, _mon.find_renode
BOOT_ELF, BOOT_VTOR, ELF, IMAGE_VTOR = _mon.BOOT_ELF, _mon.BOOT_VTOR, _mon.ELF, _mon.IMAGE_VTOR
FAITHFUL_MIPS, IDLE_MIPS, LOOP_SLICE_US = _mon.FAITHFUL_MIPS, _mon.IDLE_MIPS, _mon.LOOP_SLICE_US
FLAG_TERMINATE, LIMB_REPL, MPU_OFF = _mon.FLAG_TERMINATE, _mon.LIMB_REPL, _mon.MPU_OFF
PRIORITY, PROMPT, QUANTUM, READY_S = _mon.PRIORITY, _mon.PROMPT, _mon.QUANTUM, _mon.READY_S
SCALE_S, SCRIPT, UID_AT, WORK = _mon.SCALE_S, _mon.SCRIPT, _mon.UID_AT, _mon.WORK
check = _mon.check


class Emulator:
    """One Renode process running `elf`, its console at `url` once `start()` returns."""

    def __init__(self, elf=ELF, port=None, log=None, monitor=None, world=None,
                 mips: int | None = FAITHFUL_MIPS, boot=False,
                 *, idle_mips: int | None = IDLE_MIPS, mpu=False, cores: int | None = None):
        """`monitor`: a TCP port for Renode's monitor, a free one if None or True;
        `world`: a world's name (board/emu/worlds), its first node this board; `mips`: the
        core's instructions a virtual second, millions, the part's own by default - None for
        Renode's 100 - while an ADC waits on TRGO2, `idle_mips` else (None: `mips` throughout);
        `boot`: the bootloader from flash, blank, waiting for the host to load the image
        over Modbus (docs/BOOT.md) - host and target then run one build; `mpu`: the image's
        MPU on, as on the part, at a seventh of the speed (MPU_OFF)."""
        self.boot = boot
        self.mpu = mpu
        self.cores = cores
        self.elf = os.path.abspath(BOOT_ELF if boot and elf == ELF else elf)
        self.mips = mips
        self.idle_mips = idle_mips
        self.world = worlds.load(world) if world else None
        #: A Renode up ahead of this emulation (`warm.take`), its ports this one's: taken where the caller named
        #: no port, monitor or log of its own, None where none waits.
        self._spare = warm.take() if port is None and log is None and monitor in (None, True) else None
        self.port = port or (self._spare.port if self._spare else free_port())
        self.monitor = ((self._spare.monitor if self._spare else free_port()) if monitor in (None, True)
                        else monitor)
        self.monitor_socket = None
        self._monitor_lock = threading.Lock()
        #: The port its virtual time is served on (`_mon.clocked`), the connection kept to it and the lock a
        #: read holds: with a monitor of its own alone, as a URL carries both.
        self.clock = free_port() if self.monitor else None
        self.clock_socket, self.clock_lock = None, threading.Lock()
        #: Wall seconds a virtual second, as last measured: the host's waits are stretched by
        #: it (coaxial.comm.transport). The image sets it - at 475 MIPS the app 5, 18-22
        #: under the drive, its bootloader 9.
        self.time_scale = 1.0
        #: The same with the core kept awake, WFI a no-op: a request's pace, which an idle
        #: core's load understates - asleep it keeps real time, and replies came after the
        #: host had given up. The least the host waits by.
        self.awake_scale = 1.0
        self.url = (FRAMES % self.port + '?monitor=%d&clock=%d' % (self.monitor, self.clock)
                    if self.monitor else FRAMES % self.port)
        self.consoles = [self.port]
        #: The port its spare built a first node's console on: a limb's first console, and swept with the rest.
        self._ahead = (self._spare.console,) if self._spare else ()
        #: The units its images answer to: the app's 1, none while blank in the bootloader.
        self.units = () if boot else (1,)
        self.log = log
        self._sink = None
        self.process = None

    def script(self):
        """The monitor's commands that build and start the emulation."""
        return _mon.board_script(self)

    def guarded(self):
        """The MPU masked off for the machine last created, unless `mpu`."""
        return _mon.guarded(self)

    def paced(self):
        """The core's speed, if not Renode's own, for the machine last created."""
        return _mon.paced(self)

    def planted(self, node):
        """The board at `node`'s STO chain on the world library, and its world's commands."""
        return _mon.planted(self, node)

    def start(self):
        """Laid, released and answering (`laid`, `released`, `answered`): one emulation, none started beside it."""
        return self.laid().released().answered()

    def _spared(self, lines):
        """The spare this emulation had ahead, where one holds the models of its script `lines`; one that does not
        ended, and None."""
        spare, self._spare = self._spare, None
        if spare is not None and not spare.ready(models.source_of(lines)):
            spare.end()
            spare = None
        return spare

    def _rest(self, spare, lines):
        """(whether `spare` ran the script's head, the script's `lines`, those left to run) on `spare`, or all on none."""
        # What the spare ran ahead is the script's head, and the rest is run there; a spare ahead on another
        # script - a board alone, a bootloader's - is cleared of its machine and keeps the models.
        whole = spare is not None and lines[:len(spare.lines)] == spare.lines
        if spare is not None and not whole and spare.console in self.consoles:
            # The console the spare's node listens on is not free again once that node is cleared.
            self.consoles[self.consoles.index(spare.console)] = free_port()
            lines = self.script()
        return whole, lines, lines if spare is None else lines[len(spare.lines):] if whole else models.unmodelled(lines)

    def _run(self, spare, whole, composed):
        """The script `composed` run, from a Renode's start or on `spare`'s (`_taken`): the Renode's process."""
        if spare is not None:
            return self._taken(spare, whole, composed)
        self.process, self._sink, self._job = warm.spawned(self.port, self.monitor, self.log, composed,
                                                            ports=(self.clock, *self.consoles))
        return self.process

    def laid(self):
        """Renode up with this emulation built - its machines, their images and worlds loaded, its cores bound -
        and its parts held in reset: the script ends short of `start`, no instruction run, its virtual time at
        naught till `released`; its machines read off the monitor (`_mon.built`) before this returns. On the
        Renode up ahead of it where it took one that holds its models (`warm.Spare.ready`): the script's rest
        sent over that one's monitor. Refused of an emulation that runs: laid again, it failed on its own work and
        its failing stopped the Renode that ran."""
        if self.process is not None and self.process.poll() is None:
            raise RuntimeError('the emulation on %s runs already: stop it before it is started again' % self.url)
        try:
            if find_renode() is None:
                raise RuntimeError('no Renode: set RENODE, put renode on PATH, or unpack the '
                                   'portable build under %LOCALAPPDATA%/renode')
            if not os.path.exists(self.elf):
                raise RuntimeError('no image at %s - build it first' % self.elf)
            os.makedirs(WORK, exist_ok=True)
            lines = self.script()
            spare = self._spared(lines)
            whole, lines, rest = self._rest(spare, lines)
            composed = os.path.join(WORK, RUN_SCRIPT % self.port)
            with open(composed, 'w', encoding='utf-8') as f:
                f.write('\n'.join(rest) + '\n')
            # The log beside them, what Renode said as it went (CI's Release runs); the last run's
            # alone kept (`probes.swept`)
            own = os.path.join(WORK, RUN_LOG % self.port)
            self._own, self.log = self.log in (None, own), self.log or own
            process = self._run(spare, whole, composed)
            self._cores = Cored(process.pid, self.cores or getattr(self, 'nodes', 1), self.port)
            _mon.built(self, process)
            models.kept(self.port, lines)
            return self
        except BaseException:
            self.stop()
            raise

    def _taken(self, spare, whole, composed):
        """The script `composed` run on `spare`'s Renode, this emulation's from here: cleared of the spare's machine
        first unless the script goes on from it (`whole`). A script's error is said on the monitor alone, no machine
        comes of it, and the start ends with what Renode said. The Renode's process."""
        self.process, self._sink, self._job = spare.process, spare.sink, spare.job
        self.monitor_socket = spare.monitor_socket
        if spare.machine and not whole:
            self.command('Clear')
        told = self.command('include @%s' % composed.replace(os.sep, '/'))
        if 'error executing command' in told:
            raise RuntimeError('Renode ran no more of its script: %s' % told[:400])
        return spare.process

    def released(self):
        """The emulation's parts out of reset: the monitor's `start`, every machine of it from one virtual instant -
        the SIL's command, every emulation laid side by side released at once (`protocol_emulator.started`):
        each started as its own Renode came up, a body's limbs' parts began seconds apart."""
        try:
            self.command('start')
            return self
        except BaseException:
            self.stop()
            raise

    def answered(self):
        """Waited on till every console answers its help key (`_ready`): each image through main()'s init; its
        time's scale measured and told the host's clocks (`frames.CLOCKS`)."""
        try:
            self._ready(self.process)
            self.awake_scale = self.awake()
            if self.monitor:
                self.url = FRAMES % self.port + '?monitor=%d&clock=%d&scale=%.3g' % (
                    self.monitor, self.clock or 0, self.awake_scale)
            if self.monitor_socket is not None:
                self.monitor_socket.close()
                self.monitor_socket = None
            frames.CLOCKS[self.url] = {'time_scale_source': self.load,
                                       'virtual_seconds': self.virtual_seconds}
            return self
        except BaseException:
            self.stop()
            raise

    def virtual_seconds(self):
        """The emulation's elapsed virtual time, s: the board's clock on the host."""
        return _mon.virtual_seconds(self)

    def load(self):
        """Renode's Current load - wall seconds a virtual second, lately - at least 1."""
        return _mon.load(self)

    def awake(self, seconds=SCALE_S):
        """`time_scale` over `seconds` with every core kept awake."""
        return _mon.awake(self, seconds=seconds)

    def _each_cpu(self, text):
        """Monitor commands, `;` between them, on the machine's CPU."""
        for part in text.split('; '):
            self.command(part)

    def _set(self, device, **values):
        """A world device's properties on every machine, as the monitor reads numbers."""
        self._each_cpu('; '.join('%s %s %s' % (device, name, worlds.decimal(value))
                                 for name, value in values.items()))

    def heat_clock(self, haste):
        """Every plant's heat on `haste` thermal s a virtual s, as the rig sets its boards'
        observers (Coaxial63100._in_its_world)."""
        self._set(worlds.PLANT, Haste=haste)

    def room(self, ambient, air=1.0, capacity=1.0):
        """Every plant's world in a room (coaxial.model.rooms): ambient, C, air path and
        capacity scaled."""
        self._set(worlds.PLANT, Ambient=ambient, Air=air, Capacity=capacity)

    def mount(self, app):
        """Every plant's heat mounted in `app`, thermal_app_t's."""
        self._set(worlds.PLANT, Application=app)

    def airspeed(self, m_s):
        """Every plant's frame through the air at `m_s`, m/s: its heat's truth."""
        self._set(worlds.PLANT, Airspeed=m_s)

    def mounted(self):
        return worlds.mounted(self.world)

    def world_drive(self, unit=1):
        return worlds.drive_params(self.world, unit)

    def drag(self, k_drag, torque):
        """Every plant's load laid live (native.Limb.drag): drag, N m per (rad/s)^2, torque."""
        self._set(worlds.PLANT, Drag=k_drag, LoadTorque=torque)

    def model(self, j=None, b=None, load=None, unit=1):
        """The unit's motor model laid live on the plant: what is given, or with nothing its
        world's own back (an inertia of 0, world_emu.c)."""
        given = {name: value for name, value in (('Inertia', j), ('Damping', b),
                                                 ('LoadTorque', load)) if value is not None}
        self._on_unit(unit, '; '.join('%s %s %s' % (worlds.PLANT, name, worlds.decimal(value))
                                      for name, value in (given or {'Inertia': 0.0}).items()))

    def model_reset(self, unit=1):
        """The unit's rotor back to rest at theta0."""
        self._on_unit(unit, '%s ModelReset' % worlds.PLANT)

    def _on_unit(self, _unit, text):
        self._each_cpu(text)

    def pilot(self, volts, hz=PILOT_HZ, noise=0.0):
        """The master's common-mode pilot on the bus, every board's STO chain on it: its
        amplifier's amplitude, V (0 none), and Hz; the far end's 100 kHz common mode, V."""
        self._set(worlds.STO, PilotVolts=volts, PilotHz=hz, NoiseVolts=noise)

    def measure(self, seconds=SCALE_S):
        """`time_scale` over `seconds` of wall time, at least 1."""
        return _mon.measure(self, seconds=seconds)

    def _ready(self, process):
        _mon.ready(self, process)

    def said(self):
        """Renode's errors from its log, the last eight, as a message's tail."""
        return _mon.said(self)

    def command(self, text):
        """One monitor command's answer (`afe DcBusVolts 24`)."""
        with self._monitor_lock:
            return self._command(text)

    def _command(self, text):
        return _mon.send_command(self, text)

    def wait(self):
        """Until Renode exits."""
        if self.process:
            self.process.wait()

    def stop(self):
        spare, self._spare = getattr(self, '_spare', None), None
        if spare is not None:
            spare.end()
        frames.CLOCKS.pop(self.url, None)
        _mon.unclocked(self)
        if self.monitor_socket is not None:
            self.monitor_socket.close()
            self.monitor_socket = None
        if self.process and self.process.poll() is None:
            self.process.kill()
            self.process.wait()
        job, self._job = getattr(self, '_job', None), None
        untied(job)
        cores, self._cores = getattr(self, '_cores', None), None
        if cores is not None:
            cores.free()
        if self._sink is not None:
            self._sink.close()
            self._sink = None
        swept(WORK, self.port, self.log if getattr(self, '_own', False) else None,
              (self.monitor, self.clock, *self.consoles, *getattr(self, '_ahead', ())))

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()


class Limb(Emulator):
    """`nodes` boards in one Renode, on one RS485 limb as a bootloader leaves them: node i is
    unit i at position i, the last closing the termination. `url` is the host's adapter on
    the bus, `consoles` each node's console port; the nodes' machines are node1..nodeN."""

    def __init__(self, nodes, elf=ELF, log=None, monitor=None, world=None,
                 mips: int | None = FAITHFUL_MIPS,
                 baud=None, *, boot=False, idle_mips: int | None = IDLE_MIPS, mpu=False, first=1,
                 cores: int | None = None):
        """`baud`: the bus's rate, bits a second - the app starts at the record's, 115 200, the
        bootloader (`boot`, each node blank until the host loads it) at BOOT_BAUD."""
        super().__init__(elf, log=log, monitor=monitor, world=world, mips=mips, boot=boot,
                         idle_mips=idle_mips, mpu=mpu, cores=cores)
        self.baud = baud or (BOOT_BAUD if boot else None)
        self.nodes = nodes
        #: The unit its first node answers as, the rest after it: a craft's board a Renode of its own is unit
        #: `first` alone (`protocol_emulator`, `first=`).
        self.first = first
        self.units = () if boot else tuple(range(first, first + nodes))
        self.consoles = [*self._ahead, *(free_port() for _ in range(nodes - len(self._ahead)))]

    def script(self):
        """The board's script once a node, its name, port and console written in."""
        return _mon.limb_script(self)

    def bus_rate(self, baud):
        """The host's adapter at `baud`, bits a second, as its port sets it."""
        if baud and baud != self.baud:
            self._on_machines((1,), 'sysbus.gpioPortK.adapterBus BaudRate %d' % baud)
            self.baud = baud

    def _each_cpu(self, text):
        """A monitor command on every node's CPU, node1 the machine after."""
        self._on_machines(range(1, self.nodes + 1), text)

    def _on_unit(self, unit, text):
        """Monitor commands, `;` between them, on `unit`'s machine (node `unit - first + 1`), node1 the machine
        after."""
        self._on_machines((unit - self.first + 1,), text)

    def held(self, unit, on=True):
        """`unit`'s core held where `on`, as a part not yet powered, or let go."""
        self._on_unit(unit, 'cpu IsHalted %s' % ('true' if on else 'false'))

    def _on_machines(self, units, text):
        """`text`'s commands, `;` between them, on each of `units`' machines, node1 the machine after: the
        machine set and its commands under the monitor's lock as one. The monitor's machine is the Renode's own,
        one for every caller: set a command at a time, a quad's four boards armed side by side moved it under
        each other and a pilot went to another node - 25 rounds of 25 four nodes set at once, each read back,
        had a node wrong, and a board left with no pilot armed into an nFAULT low."""
        with self._monitor_lock:
            for unit in units:
                self._command('mach set "node%d"' % unit)
                for part in text.split('; '):
                    self._command(part)
            self._command('mach set "node1"')


def main():
    parser = argparse.ArgumentParser(description='The board\'s MCU emulated on Renode.')
    parser.add_argument('--elf', default=ELF, help='the application image (default: Debug)')
    parser.add_argument('--port', type=int, help='the console\'s TCP port (default: a free one)')
    parser.add_argument('--nodes', type=int, default=0, help='a limb of this many boards')
    parser.add_argument('--world', choices=worlds.names(), help='what the motors turn')
    parser.add_argument('--boot', action='store_true',
                        help='the bootloader, blank, waiting for the host to load the image')
    parser.add_argument('--log', help='Renode\'s output into this file')
    parser.add_argument('--monitor', type=int, help='Renode\'s monitor on this TCP port')
    parser.add_argument('--check', action='store_true',
                        help='up, the image\'s version read through the library, down: one line')
    args = parser.parse_args()
    emu = (Limb(args.nodes, args.elf, args.log, args.monitor, args.world, boot=args.boot)
           if args.nodes
           else Emulator(args.elf, args.port, args.log, args.monitor, args.world,
                         boot=args.boot))
    if args.check:
        return check(emu)
    with emu:
        print('%s, %.1f wall s a virtual s' % (emu.url, emu.time_scale), flush=True)
        if args.nodes:
            for unit, port in enumerate(emu.consoles, 1):
                print('node%d console %s' % (unit, FRAMES % port), flush=True)
        try:
            emu.wait()
        except KeyboardInterrupt:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
