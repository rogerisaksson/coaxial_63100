"""Renode script builders, speed pacing, readiness checks, and TCP monitor transport."""
import contextlib
import math
import os
import re
import socket
import struct
import subprocess
import threading
import time

from coaxial.devices.boot import BOOT_BAUD, HAND_AT, HAND_MAGIC
from machine.rig import links
from tools import REPO
from tools.emu import world as worlds
from tools.emu.models import WORK, one_source
from tools.emu.probes import ANSI, answers, boot_answers, find_renode, heard_quiet, heard_until

SCRIPT = 'board/emu/coaxial_63100.resc'
LIMB_REPL = 'board/emu/coaxial_63100_limb.repl'
#: The image: COAXIAL_ELF, else the Debug build; the bootloader beside it.
ELF = os.environ.get('COAXIAL_ELF') or os.path.join(REPO, 'build', 'Debug', 'coaxial_63100.elf')
BOOT_ELF = os.path.join(os.path.dirname(ELF), 'coaxial_63100_boot.elf')
#: Where each runs from: the bootloader from flash, the image from D2 SRAM (docs/BOOT.md).
BOOT_VTOR = 0x08000000
IMAGE_VTOR = 0x30000000

#: Renode's start, the 14 C# peripheral models compiled, the image booted: 120 s under full-suite load.
READY_S = 120.0

#: The monitor's prompt, `(machine)` after a line's end - Renode ends lines \n\r or \r\r\n.
PROMPT = re.compile(r'[\r\n]\([^)\r\n]*\)\s*$')

#: assign's flag in the handover slot: the last node closes the termination.
FLAG_TERMINATE = 0x01
#: The 96-bit unique id (UID_BASE): its first word told apart per node.
UID_AT = 0x1FF1E800

#: The core's instructions a virtual second, the default: the part's 475 M. At Renode's own 100 M a
#: 240 B echo blast at 10 Mbit lost 12 of 200, and the drive's ISR (2 922 cycles) outran its
#: 20 us period and starved the link.
FAITHFUL_MIPS = 475

#: The core's speed while no ADC waits on TRGO2 - no drive runs to the part's budget. The
#: polls' register accesses, 17 a pass, cost the same at any rate: idle with the AFE on 2.0
#: wall s a virtual s at 100, 1.2 at 50, 1.4 at 25, 475's 5.2.
IDLE_MIPS = 50

#: How far a limb's boards run apart before they wait for each other, s: 8 idle boards run
#: 390 M instructions a wall second in all at 500 us, 387 M at 100 us, 367 M at 1 ms (MPU off). The bus's bytes cross at these boundaries, under RTU's t1.5 of 750 us: 1 ms
#: broke every frame longer than a quantum's bytes.
QUANTUM = '0.0005'

#: main()'s time between the handlers while an ADC waits on TRGO2, us, the rest skipped
#: (Coaxial63100_Plant.LoopSlice): under the drive 2.5 wall s a virtual s against 16.5 whole,
#: 0.25 us 2.4, 1 us 5.3. Paced emulators only.
LOOP_SLICE_US = 0.5

#: MPU_CTRL.ENABLE masked on the bus, the image's MPU off: tlib walks the MPU on every access
#: inside an enabled region's span whose subregion is disabled - CubeMX's 4 GB region, SRD 0x87,
#: spans ITCM, DTCM and D2 SRAM. Idle at 100 MIPS 8.2 -> 1.4 wall s a virtual s.
#: The suites run it on (`mpu`).
MPU_OFF = 'sysbus SetHookBeforePeripheralWrite sysbus.nvic "value = value & ~1" <0xD94, 0xD97>'

#: A CPU's translation cache at its least, bytes, in a Renode's own config (`settings`): at Renode's own least
#: a board held ~50 MB more - one board 357 -> 286 MB private, a limb of four 674 -> 477 - at one pace, a held
#: drive's 5.4-5.8 wall s a virtual s against 5.3-5.9 alternated; the cache grows from here where an image fills it.
MIN_TB_SIZE = 8 << 20

#: Wall s the emulation's speed is taken over once up, and the share of them a first look takes (`awake`).
SCALE_S = 1.0
GLANCE = 0.25
#: How often a start asks Renode how far it has come, s.
POLL_S = 0.05
#: How long a clock port is given to take a connection, s: one that takes none is asked no more (`ticked`).
CLOCK_S = 0.5
#: How long the monitor is given to answer a command, s.
ANSWER_S = 30.0
#: Upper multiplier on `awake_scale` and hard cap for Renode's instantaneous `Current load`:
#: a single-quantum host preemption or GC pause spikes `Current load` into hundreds or
#: Infinity, stretching silent replies past the watchdog even once virtual time has elapsed;
#: `Transport._first_byte` still waits on the real virtual clock up to `STALL_X * budget`.
LOAD_CEILING_X = 4.0
MAX_TIME_SCALE = 60.0
_AWAKE_LOCK = threading.Lock()

#: Renode above the host's other apps on Windows, which stretched its pace between two
#: measures; not high: eight limbs' processes would starve the desktop.
PRIORITY = getattr(subprocess, 'ABOVE_NORMAL_PRIORITY_CLASS', 0)


def settings(port):
    """A Renode's own config, the one on `port`: its monitor history - Renode rewrites the history after every
    command, and a body's limbs sharing %APPDATA%'s collided, an IOException, the limb gone - and its CPUs'
    translation cache from MIN_TB_SIZE."""
    return ('[general]\nhistory-path = %s\n[translation]\nmin-tb-size = %d\n'
            % (os.path.join(WORK, 'history_%d' % port), MIN_TB_SIZE))


#: A bootloader node's reset once its flash is laid: the vector table's place, and nothing loaded again - a
#: part's flash keeps its bootloader. The script's own reset loads the ELF anew, and Renode zero-fills the ELF's
#: NOLOAD handover slot with it: the application's `stay` was lost at its own reset, and the bootloader ran the
#: image again where a part's waits for the master.
KEPT_RESET = ['macro reset', '"""', '    cpu VectorTableOffset 0x%08X' % BOOT_VTOR, '"""']


def board_script(emu):
    """The monitor's commands that build a single-board emulation, its part held in reset - not started
    (`Emulator.released`): the board's script, its models one source (`one_source`), after its port and image."""
    with open(os.path.join(REPO, SCRIPT), encoding='utf-8') as f:
        board = [line for line in f.read().splitlines() if not line.startswith(':')]
    return (['$port=%d' % emu.port, '$elf=@%s' % emu.elf.replace(os.sep, '/')]
            + (['$vtor=0x%08X' % BOOT_VTOR] if emu.boot else [])
            + one_source(board) + (KEPT_RESET if emu.boot else []) + emu.planted(0) + emu.guarded() + emu.paced()
            + ['emulation SetGlobalQuantum "%s"' % QUANTUM] + _clock(emu))


def _board():
    """The board's script less its variables and its name: (its models' includes, the lines that build a board)."""
    with open(os.path.join(REPO, SCRIPT), encoding='utf-8') as f:
        lines = [line for line in f.read().splitlines() if not line.startswith(('$', ':'))]
    return ([line for line in lines if line.startswith('include ')],
            [line for line in lines if not line.startswith('include ')])


def limb_head(elf):
    """A limb's script before its first node: the image named, the models loaded."""
    return ['$elf=@%s' % elf.replace(os.sep, '/')] + one_source(_board()[0])


def node_board(node, port, vtor=IMAGE_VTOR):
    """The lines that build a limb's node `node`, its console on `port`, its image run from `vtor`: the board as
    its script builds it, in reset - before the node's world, pace and place on the limb. A Renode up ahead of
    its machine runs a first node's so (`tools.emu.warm`), the script's rest left to the emulator that takes it."""
    return [line.replace('$name', '"node%d"' % node).replace('$port', str(port))
            .replace('$console', '"node%d-console"' % node).replace('$vtor', '0x%08X' % vtor)
            for line in _board()[1]]


def limb_script(limb):
    """The board's script once a node, its name, port and console written in: Renode
    does not see variables set between two includes of one script. The limb's parts held in reset - not
    started (`Emulator.released`)."""
    out = limb_head(limb.elf)
    for node, port in enumerate(limb.consoles, 1):
        unit = limb.first + node - 1
        flags = FLAG_TERMINATE if node == limb.nodes else 0
        out += node_board(node, port, BOOT_VTOR if limb.boot else IMAGE_VTOR) + (KEPT_RESET if limb.boot else [])
        out += limb.planted(node - 1) + limb.guarded() + limb.paced()
        if not limb.boot:
            # As a bootloader leaves it; a node in boot mode is blank, the host assigns it.
            out += ['sysbus WriteDoubleWord 0x%08X 0x%08X' % (HAND_AT, HAND_MAGIC),
                    'sysbus WriteDoubleWord 0x%08X 0x%08X' % (HAND_AT + 8,
                                                              unit | unit << 8 | flags << 16)]
        out += ['sysbus WriteDoubleWord 0x%08X 0x%08X' % (UID_AT, 0x63100000 | unit),
                # Each board within the tolerances: the front end's errors drawn from
                # its UID.
                '%s NoiseSeed %d' % (worlds.AFE, 0x63100000 | unit)]
    for node in range(1, limb.nodes + 1):
        out += ['mach set "node%d"' % node, 'sysbus.gpioPortA.transceiverA Bus "limb"']
    out += ['emulation SetGlobalQuantum "%s"' % QUANTUM,
            'mach set "node1"', 'machine LoadPlatformDescription @%s' % LIMB_REPL,
            'sysbus.gpioPortK.adapterBus Bus "limb"']
    out += ['sysbus.gpioPortK.adapterBus BaudRate %d' % limb.baud] if limb.baud else []
    out += ['sysbus.gpioPortK.adapterHost Listen %d' % limb.port]
    return out + _clock(limb)


def _clock(emu):
    """The lines that serve `emu`'s virtual time on its clock port, where it has one."""
    port = getattr(emu, 'clock', None)
    return clocked(port) if port else []


def guarded(emu):
    """The MPU masked off for the machine last created, unless `mpu`."""
    return [] if emu.mpu else [MPU_OFF]


def paced(emu):
    """The core's speed, if not Renode's own, for the machine last created: IDLE_MIPS until
    an ADC waits on TRGO2 and `mips` while one does, or `mips` throughout where `idle_mips`
    is None or the bootloader runs."""
    if not emu.mips:
        return []
    if emu.idle_mips and not emu.boot:
        return ['cpu PerformanceInMips %d' % emu.idle_mips,
                'sysbus.gpioPortE.plant BusyMips %d' % emu.mips,
                'sysbus.gpioPortE.plant IdleMips %d' % emu.idle_mips,
                'sysbus.gpioPortE.plant LoopSlice %g' % LOOP_SLICE_US]
    return ['cpu PerformanceInMips %d' % emu.mips]


def planted(emu, node):
    """The board at `node`'s STO chain on the world library, and its world's commands if it
    has a world."""
    library = worlds.library()
    chain = ['%s Node %d' % (worlds.STO, node),
             '%s Library "%s"' % (worlds.STO, library.replace(os.sep, '/'))]
    if emu.world is None:
        return chain + ['%s DcBusVolts %s' % (worlds.AFE, worlds.decimal(worlds.LINK_VOLTS)),
                        '%s NtcCelsius %s' % (worlds.AFE, worlds.decimal(worlds.IDLE_NTC_C))]
    unit = getattr(emu, 'first', 1) + node
    return chain + worlds.commands(emu.world, node, library, first=node == 0,
                                   count=getattr(emu, 'nodes', 1), unit=unit)


def clocked(port):
    """The monitor's lines that serve the emulation's virtual time on `port`: a byte asks, eight answer - its
    elapsed seconds, a double. The monitor writes an answer a character at a time, 7 ms at its median and 23 at
    its mean a read with one in ten past 35; the port answers in 0.09 ms, and a request, a read or two of the
    board's clock in each, came from 22-28 ms at its mean to 13, one in ten past 14-16 against 35-88. Whatever
    fails here is left: a host the port does not answer asks the monitor (`virtual_seconds`)."""
    return ['python', '"""', 'try:', '    import System, clr',
            '    clr.AddReference("System.Net.Sockets")', '    clr.AddReference("System.Net.Primitives")',
            '    from System.Net import IPAddress', '    from System.Net.Sockets import TcpListener',
            '    from System.Threading import Thread, ThreadStart',
            '    _clock_port = TcpListener(IPAddress.Loopback, %d)' % port, '    _clock_port.Start()',
            '    def _clock_told(client):', '        try:', '            client.NoDelay = True',
            '            stream, asked = client.GetStream(), System.Array.CreateInstance(System.Byte, 1)',
            '            while stream.Read(asked, 0, 1) == 1:',
            '                now = emulationManager.Instance.CurrentEmulation.MasterTimeSource.ElapsedVirtualTime',
            '                stream.Write(System.BitConverter.GetBytes(now.TotalSeconds), 0, 8)',
            '        except Exception:', '            pass',
            '    def _clock_heard(port=_clock_port):', '        while True:',
            '            client = port.AcceptTcpClient()',
            '            reader = Thread(ThreadStart(lambda client=client: _clock_told(client)))',
            '            reader.IsBackground = True', '            reader.Start()',
            '    _clock_thread = Thread(ThreadStart(_clock_heard))', '    _clock_thread.IsBackground = True',
            '    _clock_thread.Start()', 'except Exception:', '    pass', '"""']


def ticked(holder):
    """The emulation's virtual seconds off its clock port (`clocked`), `holder`'s `clock`, on a connection kept
    (`clock_socket`); None where it has no port or the port does not answer, and then asked no more."""
    port = getattr(holder, 'clock', None)
    if not port:
        return None
    try:
        if holder.clock_socket is None:
            holder.clock_socket = socket.create_connection((links.LOOPBACK, port), timeout=CLOCK_S)
            holder.clock_socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        holder.clock_socket.sendall(b'\x00')
        told = b''
        while len(told) < 8:
            more = holder.clock_socket.recv(8 - len(told))
            if not more:
                raise OSError('the clock port closed')
            told += more
        return struct.unpack('<d', told)[0]
    except OSError:
        unclocked(holder)
        holder.clock = None
        return None


def unclocked(holder):
    """`holder`'s connection to its clock port closed."""
    sock, holder.clock_socket = getattr(holder, 'clock_socket', None), None
    if sock is not None:
        with contextlib.suppress(OSError):
            sock.close()


def virtual_seconds(emu):
    """The emulation's elapsed virtual time, s: the board's clock on the host, off its clock port where it
    has one (`ticked`), else the monitor's answer."""
    lock = getattr(emu, 'clock_lock', None)
    told = None
    if lock is not None:
        with lock:
            told = ticked(emu)
    if told is not None:
        return told
    info = emu.command('emulation GetTimeSourceInfo')
    said_m = re.search(r'Elapsed Virtual Time: (\S+)', info)
    if said_m is None:
        raise RuntimeError('Renode gave no virtual time: %r' % info[:200])
    h, m, s = said_m.group(1).split(':')
    return (int(h) * 60 + int(m)) * 60 + float(s)


def load(emu):
    """Renode's Current load - wall seconds a virtual second, lately - at least `awake_scale`,
    bounded against single-quantum preemption spikes and non-finite readings."""
    said_m = re.search(r'Current load: (\S+)', emu.command('emulation GetTimeSourceInfo'))
    if not said_m:
        return emu.time_scale
    try:
        current = float(said_m.group(1))
    except ValueError:
        return emu.time_scale
    if not math.isfinite(current) or current <= 0.0:
        return emu.time_scale
    floor = max(1.0, min(emu.awake_scale, MAX_TIME_SCALE))
    ceiling = min(max(floor * LOAD_CEILING_X, floor), MAX_TIME_SCALE)
    return min(max(floor, current), max(floor, ceiling))


def _awake_slot(emu):
    """Acquire `_AWAKE_LOCK` only when `emu` has no dedicated pinned CPU core(s)."""
    cores = getattr(getattr(emu, '_cores', None), 'holds', None)
    return contextlib.nullcontext() if cores else _AWAKE_LOCK


def awake(emu, seconds=SCALE_S):
    """`time_scale` over `seconds` with every core kept awake: WFI a no-op, taken up once
    the translations holding it are cleared."""
    with _awake_slot(emu):
        emu._each_cpu('cpu WfiAsNop true; cpu ClearTranslationCache')
        try:
            # A glance first: a core that keeps real time awake reads 1.00 over any window - the app's at
            # 1.0, 0.5, 0.25 and 0.1 s alike - and the whole measure, 2.5 s of every start, is the slow core's.
            time.sleep(seconds * GLANCE)        # the image translated afresh first
            if emu.measure(seconds * GLANCE) <= 1.0:
                return emu.time_scale
            time.sleep(seconds)
            return emu.measure(seconds)
        finally:
            emu._each_cpu('cpu WfiAsNop false; cpu ClearTranslationCache')


def measure(emu, seconds=SCALE_S):
    """`time_scale` over `seconds` of wall time, in `[1.0, MAX_TIME_SCALE]`."""
    virtual, wall = emu.virtual_seconds(), time.perf_counter()
    time.sleep(seconds)
    virtual2, wall2 = emu.virtual_seconds(), time.perf_counter()
    raw = (wall2 - wall) / max(virtual2 - virtual, 1e-9)
    emu.time_scale = min(max(1.0, raw), MAX_TIME_SCALE)
    return emu.time_scale


def listening(log, process, deadline):
    """Until Renode's log `log` says its monitor listens, `process` ends or `deadline` (time.perf_counter's) passes;
    whether it listens. A connect to a port nothing listens on yet is refused only at its timeout here, 2.0 s
    a try: asked for by connecting, a start learned of its Renode in steps of two seconds."""
    while process.poll() is None and time.perf_counter() < deadline:
        try:
            with open(log, encoding='utf-8', errors='replace') as f:
                if 'Monitor available' in f.read(4096):
                    return True
        except OSError:
            pass
        time.sleep(POLL_S)
    return False


def built(emu, process):
    """Until the monitor names every machine the script builds (`mach`): Renode up, its script run, its parts
    held in reset - not started (`Emulator.released`)."""
    nodes = getattr(emu, 'nodes', 0)
    want = ['node%d' % unit for unit in range(1, nodes + 1)] if nodes else ['coaxial_63100']
    deadline = time.perf_counter() + READY_S
    listening(emu.log, process, deadline)
    while True:
        if process.poll() is not None:
            err = emu.said()
            emu.stop()
            raise RuntimeError('Renode exited with %d%s' % (process.returncode, err))
        try:
            listed = emu.command('mach')
        except (OSError, socket.timeout) as exc:
            listed = 'no answer on its monitor (%r)' % exc
        if all(name in listed for name in want):
            return
        if time.perf_counter() > deadline:
            err = emu.said()
            emu.stop()
            raise RuntimeError('Renode built %s of %s in %.0f s%s' % (listed[-160:], want, READY_S, err))
        time.sleep(POLL_S)


def ready(emu, process):
    """Until every console answers its help key: Renode up, each image through main()'s
    init and polling its console."""
    deadline = time.perf_counter() + READY_S * len(emu.consoles)
    for port in emu.consoles:
        while not (boot_answers(port) if emu.boot else answers(port)):
            if process.poll() is not None:
                err = emu.said()
                emu.stop()
                raise RuntimeError('Renode exited with %d%s' % (process.returncode, err))
            if time.perf_counter() > deadline:
                err = emu.said()
                emu.stop()
                raise RuntimeError('the emulated board on %d did not answer%s' % (port, err))
            time.sleep(POLL_S)


def said(emu):
    """Renode's errors from its log, the last eight, as a message's tail."""
    if not emu.log:
        return ''
    try:
        with open(emu.log, encoding='utf-8', errors='replace') as f:
            lines = [line.strip() for line in f
                     if 'ERROR' in line or 'xception' in line or 'abort' in line.lower()]
    except OSError:
        return ''
    return (':\n  ' + '\n  '.join(lines[-8:])) if lines else ''


def hung_up(emu):
    """The connection `emu` keeps to its monitor closed, where it has one: the next command opens it anew."""
    sock, emu.monitor_socket = emu.monitor_socket, None
    if sock is not None:
        with contextlib.suppress(OSError):
            sock.close()


def send_command(emu, text):
    if emu.monitor_socket is None:
        sock = socket.create_connection((links.LOOPBACK, emu.monitor), timeout=2.0)
        try:
            sock.settimeout(0.1)
            heard_quiet(sock, 0.5, 10.0)
        except BaseException:
            sock.close()
            raise
        emu.monitor_socket = sock
    try:
        emu.monitor_socket.sendall(text.encode() + b'\n')
        raw = heard_until(emu.monitor_socket, PROMPT, ANSWER_S)
        clean = ANSI.sub('', raw.decode('utf-8', 'replace'))
        if PROMPT.search(clean) is None:
            hung_up(emu)
    except BaseException:
        hung_up(emu)
        raise
    lines = [line.strip() for line in clean.splitlines()]
    return '\n'.join(line for line in lines[1:-1] if line)


def check(emu):
    """The image up on Renode and answering the library: its version in one line and 0, or the
    reason and 1 - setup.ps1's last stage."""
    from coaxial import Coaxial63100

    try:
        with emu:
            rig = Coaxial63100(port=emu.url, own_image=False).open()
            try:
                v = rig.board.version_info
            finally:
                rig.close()
            print('firmware %s, protocol %d.%d, built %s; awake %.1f wall s a virtual s'
                  % (v.get('firmware'), v.get('proto_major', 0), v.get('proto_minor', 0),
                     v.get('build', '?'), emu.awake_scale), flush=True)
        return 0
    except Exception as exc:              # the reason is the answer
        print('%s: %s' % (type(exc).__name__, exc), flush=True)
        return 1


_REEXPORTS = (BOOT_BAUD, find_renode)
