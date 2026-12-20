"""The emulation's sockets and process, probed.

A console's answer, a bootloader's, bytes until a pattern or a quiet, and Renode found, tied to
this process's life and bound to cores of its own (`Cored`).
"""
import contextlib
import ctypes
import functools
import glob
import itertools
import os
import re
import shutil
import socket
import time

from coaxial.comm import protocol
from coaxial.comm.protocol import BootOp
from coaxial.devices.boot import BLANK_UNIT
from machine.rig import links
from tools.emu.protocol_frames import frame

#: The monitor's colour codes, stripped before its output is read.
ANSI = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]')
#: Renode's executable in its portable build on Windows.
RENODE_EXE = 'renode.exe'
#: A run's own files in a Renode's work, by the port it is named by: its composed script, the script a spare ran ahead,
#: its log, and its config's lock (`swept` takes them back).
RUN_SCRIPT, AHEAD_SCRIPT, RUN_LOG = 'run_%d.resc', 'warm_%d.resc', 'renode_%d.log'
RUN_LOCK = 'renode_%d.config.lock'
#: Where a core's GROUP_AFFINITY holds its group, bytes into Windows' SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX.
GROUP_AT = 40


class _Limits(ctypes.Structure if os.name == 'nt' else object):
    """JOBOBJECT_EXTENDED_LIMIT_INFORMATION, its basic limits and I/O counters inline."""
    if os.name == 'nt':
        _fields_ = [('per_process_time', ctypes.c_int64), ('per_job_time', ctypes.c_int64),
                    ('flags', ctypes.c_uint32), ('min_ws', ctypes.c_size_t),
                    ('max_ws', ctypes.c_size_t), ('processes', ctypes.c_uint32),
                    ('affinity', ctypes.c_size_t), ('priority', ctypes.c_uint32),
                    ('scheduling', ctypes.c_uint32), ('io', ctypes.c_uint64 * 6),
                    ('process_memory', ctypes.c_size_t), ('job_memory', ctypes.c_size_t),
                    ('peak_process', ctypes.c_size_t), ('peak_job', ctypes.c_size_t)]


def tied(process):
    """On Windows, a job that ends `process` when this one ends, killed or not - a script
    killed mid-run left its Renode running for hours. The job's handle, kept."""
    if os.name != 'nt':
        return None
    kernel = ctypes.windll.kernel32
    kernel.CreateJobObjectW.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    kernel.CreateJobObjectW.restype = ctypes.c_void_p
    kernel.SetInformationJobObject.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint32]
    kernel.SetInformationJobObject.restype = ctypes.c_int
    kernel.AssignProcessToJobObject.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    kernel.AssignProcessToJobObject.restype = ctypes.c_int
    kernel.CloseHandle.argtypes = [ctypes.c_void_p]
    kernel.CloseHandle.restype = ctypes.c_int
    job = kernel.CreateJobObjectW(None, None)
    if not job:
        return None
    limits = _Limits()
    limits.flags = 0x2400                                  # KILL_ON_JOB_CLOSE | DIE_ON_UNHANDLED_EXCEPTION
    ok_info = kernel.SetInformationJobObject(ctypes.c_void_p(job), 9, ctypes.byref(limits), ctypes.sizeof(limits))
    ok_proc = ok_info and kernel.AssignProcessToJobObject(ctypes.c_void_p(job), ctypes.c_void_p(int(process._handle)))
    if not ok_proc:
        kernel.CloseHandle(ctypes.c_void_p(job))
        return None
    return job


def untied(job):
    """Close a Windows job handle returned by `tied`."""
    if os.name == 'nt' and job:
        kernel = ctypes.windll.kernel32
        kernel.CloseHandle.argtypes = [ctypes.c_void_p]
        kernel.CloseHandle.restype = ctypes.c_int
        kernel.CloseHandle(ctypes.c_void_p(job))


def find_renode():
    """Renode's executable, or None."""
    named = os.environ.get('RENODE') or shutil.which('renode')
    if named and os.path.exists(named):
        return named
    local = os.path.join(os.environ.get('LOCALAPPDATA', ''), 'renode', 'renode_*', RENODE_EXE)
    found = sorted(glob.glob(local))
    return found[-1] if found else None


class Cored:
    """Renode `pid`, a CPU thread a machine (docs/findings/emulation.md), on `machines` cores while it runs.
    Left where Renode's host is held - a relay's job on one core, a loop on a core of its own - Renode's threads
    and the host shared that core's processors and the boards answered late: a limb of three a one-byte NoReply,
    one board at full pace a CrcError. Renode's cores are those the relay sent along with a job whose suite
    asked (`focus.SENT`, or `sent`, a mask). With none sent - a page's, a flight's, a tool's - Renode takes so
    many where they are free (`placed.claim`), else any of the processors given but the system's (processor 0's
    core: the operating system keeps one), and books them in the
    machine's ledger (or `ledger`) while it runs: the relays count them."""

    @staticmethod
    def _claimed(machines):
        """[(a core's mask, what holds it)] of a core each for `machines`, or none of them where the host is short."""
        from machine.process import placed
        claims = [placed.claim() for _ in range(machines)]
        if all(mask for mask, _held in claims):
            return claims
        for _mask, held in claims:
            placed.free(held)
        return []

    def __init__(self, pid, machines, port, sent=None, ledger=None):
        from machine.process import placed
        from tools.dev import focus
        cores = [mask for _klass, mask in placed.topology()[0]]
        sent = int(os.environ.get(focus.SENT, '0'), 16) if sent is None else sent
        self.holds, self.booking = [], None
        if sum(1 for core in cores if core & sent == core) >= machines:
            placed.bind(pid, sent)
            return
        claims = self._claimed(machines)
        self.holds = [held for _mask, held in claims]
        # Short of cores of its own in this processor group, leave unbound when other Windows processor groups
        # hold idle physical cores so Windows schedules across groups; otherwise bind off processor 0.
        if self.holds:
            placed.bind(pid, sum(mask for mask, _held in claims))
        elif _other_group_cores() == 0:
            placed.bind(pid, sum(core for core in cores if not core & 1) or sum(cores))
        self.booking = os.path.join(ledger or focus.LEDGER, '%d-renode-%d' % (os.getpid(), port))
        # Laid whole (`booked`), outside the ledger's lock: every relay's batons hold it in turn, and a page's
        # emulator would wait seconds behind them.
        with contextlib.suppress(OSError):
            focus.booked(self.booking, 0.0, pid, os.getpid(), machines)

    def free(self):
        """Renode's cores let go and the booking gone."""
        from machine.process import placed
        for held in self.holds:
            placed.free(held)
        self.holds = []
        if self.booking is not None:
            with contextlib.suppress(OSError):
                os.remove(self.booking)
            self.booking = None


class _ProcNum(ctypes.Structure):
    """Windows PROCESSOR_NUMBER struct (`group`, `number`, `reserved`)."""
    _fields_ = [('group', ctypes.c_ushort), ('number', ctypes.c_ubyte), ('reserved', ctypes.c_ubyte)]


@functools.cache
def _other_group_cores():
    """Physical cores in Windows processor groups other than this thread's own; 0 on single-group or non-Windows hosts."""
    if os.name != 'nt':
        return 0
    import struct
    from ctypes import wintypes
    relation_core = 0
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    size, here = wintypes.DWORD(0), _ProcNum()
    try:
        kernel.GetLogicalProcessorInformationEx(relation_core, None, ctypes.byref(size))
        raw = ctypes.create_string_buffer(size.value)
        if not size.value or not kernel.GetLogicalProcessorInformationEx(relation_core, raw, ctypes.byref(size)):
            return 0
        kernel.GetCurrentProcessorNumberEx(ctypes.byref(here))
    except AttributeError:
        return 0
    extra, at = 0, 0
    while at < size.value:
        relation, length = struct.unpack_from('<II', raw, at)
        if relation == relation_core and struct.unpack_from('<H', raw, at + GROUP_AT)[0] != here.group:
            extra += 1
        at += length
    return extra


def free_cores(host=None):
    """The physical cores free for Renode's boards now - a core a board, as `Cored` binds them -: as many as
    `placed.claim` takes, let go at once, plus physical cores in other Windows processor groups where present.
    None of them the system's (processor 0's, `placed.apart`) nor a loop's cache group."""
    from machine.process import placed
    held = []
    try:
        while True:
            mask, got = placed.claim(host)
            if not mask:
                other = (_other_group_cores()
                         if host is None and os.environ.get(placed.FLOAT, '0') == '0' and not placed.told()
                         else 0)
                return len(held) + other
            held.append(got)
    finally:
        for got in held:
            placed.free(got)


def renode_cores(host=None, sim_running=False):
    """Free cores available for Renode after keeping Windows (Core 0 via `placed.apart`) and at least one
    core for SIM (`sim_running` or an active loop cache group); remaining cores run Renode 1:1."""
    from machine.process import placed
    raw = free_cores(host)
    sim_held = sim_running or placed.loop_active(host)
    return raw if sim_held else max(0, raw - 1)


def split(boards, free):
    """[(first unit, nodes)] - `boards` boards from unit 1 on as many Renodes as `free` cores hold, one at least, a
    Renode a board where they all fit: best effort, the boards shared out evenly, the first the more."""
    renodes = max(1, min(boards, free))
    each, more = divmod(boards, renodes)
    out, first = [], 1
    for k in range(renodes):
        nodes = each + (k < more)
        out.append((first, nodes))
        first += nodes
    return out


#: Ephemeral-free TCP range below Linux (32768..60999) and Windows (49152..65535) client pools.
PORTS = (20000, 32000)
#: How far apart two processes' first tries lie in PORTS, a process id apart: a prime.
PID_STRIDE = 97
_PORT_SEQ = itertools.count()


def claimant(port):
    """The process that claims `port` in the machine's ledger, None where none does or its claim is half written."""
    from tools.dev import focus
    try:
        with open(os.path.join(focus.LEDGER, CLAIM % port), encoding='ascii') as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return None


#: A port's claim in the machine's ledger, by its port: a file naming the process that holds it.
CLAIM = '.port-%d'
#: The ports this process claimed and has not given back (`lost`).
_MINE: set = set()
#: The lock the ports' claims are read and written under (`bookings.Locked`), apart from the relays' own.
PORTS_LOCK = '.ports.lock'


def _dead(claim):
    """Whether the claim file `claim` is no live process's: its owner gone, or half written by one that died - a
    claim is written under the lock, and its writer would hold it still. A live owner is one that lived when the
    claim was written (`census.alive_since`): Windows gives a pid again within seconds on a busy host, and 2 of
    256 claims of 16 processes just ended read as held by whatever had their pids since."""
    from tools.dev import census
    try:
        with open(claim, encoding='ascii') as f:
            return not census.alive_since(int(f.read().strip()), os.path.getmtime(claim))
    except ValueError:
        return True
    except OSError:
        return False


def _claim_port(port):
    """Claim `port` in the machine's ledger while this process lives, a dead owner's claim taken over; whether
    claimed. Read, removed and written under one lock: two that read the same dead claim each removed it and wrote
    their own, the later the earlier's fresh one, and both held the port - 3 ports given twice and 6 asks raised
    over 3 x 300 dead ports asked by 16 processes at once, one emulator speaking to the other's Renode till its
    start timed out."""
    from tools.dev import bookings, focus
    claim = os.path.join(focus.LEDGER, CLAIM % port)
    with bookings.Locked(PORTS_LOCK):
        try:
            if os.path.exists(claim):
                if not _dead(claim):
                    return False
                os.remove(claim)
            fd = os.open(claim, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
        except OSError:                  # another's, written outside the lock by a tree that knows none
            return False
        try:
            os.write(fd, ('%d\n' % os.getpid()).encode('ascii'))
        finally:
            os.close(fd)
        return True


def let_go(port):
    """Whether `port`'s claim in the ledger is no live process's (`_dead`): none there is nobody's, and not that."""
    from tools.dev import focus
    claim = os.path.join(focus.LEDGER, CLAIM % port)
    return os.path.exists(claim) and _dead(claim)


def lost(ports):
    """Those of `ports` this process claimed (`free_port`) that the ledger now names another by: a tree that
    claims under no lock removed the claim as a dead owner's it had read just before, and wrote its own. Asked
    before a Renode is started on them - that tree's Renode and this one would both listen there."""
    return [port for port in ports if port in _MINE and claimant(port) != os.getpid()]


def unclaimed(port):
    """This process's claim on `port` given back, or a dead process's let go: a live process's is left its own."""
    from tools.dev import bookings, focus
    _MINE.discard(port)
    claim = os.path.join(focus.LEDGER, CLAIM % port)
    with bookings.Locked(PORTS_LOCK), contextlib.suppress(OSError):
        if claimant(port) == os.getpid() or (os.path.exists(claim) and _dead(claim)):
            os.remove(claim)


def unclaimed_dead():
    """Every claim of a process gone let go, and the markers an earlier claiming left; how many. A process killed
    gives none back: 476 of the ledger's 490 claims were dead owners', each read again by every search past it."""
    from tools.dev import bookings, focus
    gone = 0
    with bookings.Locked(PORTS_LOCK), contextlib.suppress(OSError):
        for name in os.listdir(focus.LEDGER):
            path = os.path.join(focus.LEDGER, name)
            if name.startswith(CLAIM[:-2]) and ('.left-' in name or _dead(path)):
                with contextlib.suppress(OSError):
                    os.remove(path)
                    gone += 1
    return gone


def free_port():
    """A free TCP port in PORTS, claimed in the ledger so outgoing client sockets and concurrent
    Renode starts cannot take that port while Renode compiles plugins before binding."""
    lo, hi = PORTS
    span = hi - lo
    start = (os.getpid() * PID_STRIDE + next(_PORT_SEQ)) % span
    for step in range(span):
        port = lo + (start + step) % span
        with socket.socket() as probe:
            try:
                probe.bind((links.LOOPBACK, port))
            except OSError:
                continue
        if _claim_port(port):
            _MINE.add(port)
            return port
    raise RuntimeError('no free emulator TCP port in %d..%d' % (lo, hi - 1))


#: The latest run's log in a Renode's work, the only one kept (`swept`).
LAST_LOG = 'renode_last.log'


def swept(work, port, log=None, ports=()):
    """What the run on `port` left in `work` gone - its script, config and its lock, history and temp - and its
    own log `log` kept as the latest run's alone (LAST_LOG): every run's kept, Renode's work came to 15 GB over
    725 runs, five of their logs past 1 GB."""
    for name in (RUN_SCRIPT, AHEAD_SCRIPT, 'renode_%d.config', RUN_LOCK, 'history_%d'):
        with contextlib.suppress(OSError):
            os.remove(os.path.join(work, name % port))
    shutil.rmtree(os.path.join(work, 'temp_%d' % port), ignore_errors=True)
    for p in {port, *ports}:
        if p:
            unclaimed(p)
    if log:
        with contextlib.suppress(OSError):
            os.replace(log, os.path.join(work, LAST_LOG))


def own_temp(path):
    """`path` made an empty directory: a Renode's temp, TMP and TEMP for it, TMPDIR where the system reads that.
    Compiling its first plugin Renode sweeps the temp's renode-<pid> of runs gone, asking whether each pid lives -
    one since a protected process's refused it, and Renode died."""
    shutil.rmtree(path, ignore_errors=True)
    os.makedirs(path)
    return dict(os.environ, TMP=path, TEMP=path, TMPDIR=path)


def answers(port):
    """Whether the console on `port` answers its help key."""
    try:
        with socket.create_connection((links.LOOPBACK, port), timeout=1.0) as s:
            s.settimeout(0.5)
            for _ in range(10):
                s.sendall(frame(b'?'))
                if b'commands:' in heard(s, 0.5, lambda got: b'commands:' in got):
                    return True
    except OSError:
        pass
    return False


def boot_answers(port):
    """Whether a bootloader on `port` answers device 11's state as a blank node."""
    from machine.rig.rtu import crc16

    body = bytes([BLANK_UNIT, 0x6E, protocol.DEVICE_BOOT, BootOp.STATE])
    try:
        with socket.create_connection((links.LOOPBACK, port), timeout=1.0) as s:
            s.settimeout(0.5)
            s.sendall(frame(body + crc16(body).to_bytes(2, 'little')))
            return heard(s, 2.0, lambda got: len(got) >= 2)[:2] == body[:2]
    except OSError:
        return False


def heard_until(s, pattern, seconds):
    """Bytes until `pattern` matches the tail, or `seconds` pass."""
    got = b''
    end = time.time() + seconds
    while time.time() < end and not pattern.search(ANSI.sub('', got.decode('utf-8', 'replace'))):
        try:
            chunk = s.recv(65536)
        except socket.timeout:
            continue
        if not chunk:
            break
        got += chunk
    return got


def heard_quiet(s, quiet, seconds):
    """Bytes until none arrive for `quiet` seconds after the first, or `seconds` pass."""
    got = b''
    end = time.time() + seconds
    last = end
    while time.time() < end and not (got and time.time() - last > quiet):
        try:
            chunk = s.recv(65536)
        except socket.timeout:
            continue
        if not chunk:
            break
        got += chunk
        last = time.time()
    return got


def heard(s, seconds, enough=None):
    """Bytes for `seconds`, until the socket closes, or until `enough` (of them, a test) holds."""
    got = b''
    end = time.time() + seconds
    while time.time() < end and not (enough is not None and enough(got)):
        try:
            chunk = s.recv(4096)
        except socket.timeout:
            continue
        if not chunk:
            break
        got += chunk
    return got
