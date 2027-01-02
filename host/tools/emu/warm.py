"""Renodes up ahead of their machines: spares with the board's models, taken by the next emulators.

A Renode is 3.7-4.2 s to its monitor before it reads a line of a script; a spare has spent them, its models'
loading and a first node's board (`emu_monitor.node_board`) before a page asks: an emulator that takes one
(`Emulator.__init__`) runs its script's rest there. A spare holds as a Renode with a board does, 270-300 MB
private, while none takes it.

    warm.start(4)        # spares brought to four, each coming up on a thread of its own
    warm.take()          # one of them, the furthest along, or None: the caller's from here on
    warm.stop()          # those none took ended, their work swept

Every Renode started here names the process that owns it in its environment (OWNER), is tied to that process
where the system ties one (`probes.tied`), and those left by an owner gone are ended by the next process that
starts one (`reaped`): none idles on behind a terminal closed or killed.
"""
import atexit
import contextlib
import glob
import os
import re
import subprocess
import threading
import time
import typing

from machine.process.forward import Forward
from tools import REPO
from tools.emu import emu_monitor as _mon, models
from tools.emu.models import renode_path
from tools.emu.probes import (AHEAD_SCRIPT, RUN_LOG, claimant, find_renode, free_port, let_go, lost, own_temp, swept, tied,
                              unclaimed_dead, untied)

#: The variable a Renode started here carries: its owner's process id.
OWNER = 'COAXIAL_RENODE_OWNER'
#: The names a Renode's process goes by: its own launcher's, or the runtime's under it.
RUNTIMES = ('renode', 'dotnet', 'mono')
#: A Renode's own config in WORK (`emu_monitor.settings`), on its command line: the port its work is named by.
_CONFIG = re.compile(r'renode_(\d+)\.config')
#: A run's config or log in WORK: its port.
_NAMED = re.compile(r'renode_(\d+)\.(?:config|log)$')

SPARES: list = []
_LOCK = threading.Lock()
#: Whether this process has ended the Renodes of owners gone, and whether it ends its spares on its way out.
ONCE = {'reaped': False, 'atexit': False}


def owned():
    """[(a Renode started here that runs, whether its owner (OWNER) lives, the port its work is named by)]."""
    import psutil
    from tools.dev import census
    found = []
    for process in psutil.process_iter(['name']):
        if not any(name in (process.info['name'] or '').lower() for name in RUNTIMES):
            continue
        try:
            owner = process.environ().get(OWNER)
            named, born = _CONFIG.search(' '.join(process.cmdline())), process.create_time()
        except (psutil.Error, OSError):
            continue
        if owner and owner.isdigit():
            # The owner is the process that lived when its Renode began: a pid is given again, and to anything.
            found.append((process, census.alive_since(int(owner), born), int(named.group(1)) if named else None))
    return found


def _left(port, path):
    """Whether the run on `port` that wrote `path` is over: the process that claimed the port (`probes.free_port`)
    lives no more, or none claimed it and no start could still be writing there (READY_S old)."""
    if claimant(port) is not None:
        return let_go(port)
    return time.time() - os.path.getmtime(path) > _mon.READY_S


def orphans():
    """The Renodes whose owner lives no more: a terminal's or a script's killed outright, where no job ended
    them with it."""
    return [process for process, lives, _port in owned() if not lives]


def reaped(work=None):
    """The orphans ended, and the work in `work` (WORK) of Renodes gone swept - a host killed sweeps nothing, and
    left a config, a history, a script, a log and a temp a run -, what no running Renode names and whose run is
    over (`_left`); counted (Renodes ended, runs swept). Once a process, before its first Renode."""
    import psutil
    with _LOCK:
        if ONCE['reaped']:
            return 0, 0
        ONCE['reaped'] = True
    work = work or _mon.WORK
    unclaimed_dead()
    ended, running = 0, set()
    for process, lives, port in owned():
        if lives:
            running.add(port)
            continue
        with contextlib.suppress(psutil.Error, OSError):
            process.kill()
            ended += 1
    gone = set()
    for path in glob.glob(os.path.join(work, 'renode_*.config')) + glob.glob(os.path.join(work, 'renode_*.log')):
        named = _NAMED.search(path)                         # the last run's log is no run's work
        with contextlib.suppress(OSError):
            if named is not None and int(named.group(1)) not in running and _left(int(named.group(1)), path):
                gone.add(int(named.group(1)))
    for port in gone:
        swept(work, port)
        with contextlib.suppress(OSError):
            os.remove(os.path.join(work, RUN_LOG % port))
    return ended, len(gone)


class Run(typing.NamedTuple):

    """A Renode as it runs: its process, its log's file, the job that ties it to this process."""

    process: subprocess.Popen
    sink: typing.Any
    job: typing.Any

    def end(self):
        """Ended, its job and its log let go."""
        if self.process.poll() is None:
            self.process.kill()
            self.process.wait()
        untied(self.job)
        self.sink.close()


def spawned(port, monitor, log, composed=None, ports=()):
    """A Renode started on `monitor`, its work under `port`'s names in WORK (`probes.swept` takes them back), its
    output into `log`; `composed` the script it runs from its start, none for a spare's; `ports` the others it
    will listen on - none started where another process has taken one since its claim (`probes.lost`). What a
    `Run` holds."""
    renode = find_renode()
    if renode is None:
        raise RuntimeError('no Renode: set RENODE, put renode on PATH, or unpack the portable build under '
                           '%LOCALAPPDATA%/renode')
    reaped()
    gone = lost((port, monitor, *ports))
    if gone:
        raise RuntimeError('ports %s were claimed for this Renode and are now another process\'s: none started '
                           'beside that one\'s' % gone)
    os.makedirs(_mon.WORK, exist_ok=True)
    config = os.path.join(_mon.WORK, 'renode_%d.config' % port)
    with open(config, 'w', encoding='utf-8') as f:
        f.write(_mon.settings(port))
    sink = open(log, 'w', encoding='utf-8')
    script = ['-e', 'include %s' % renode_path(composed)] if composed else []
    try:
        process = subprocess.Popen(
            [renode, '--disable-gui', '--plain', '--config', config, '-P', str(monitor), *script],
            cwd=REPO, stdout=sink, stderr=subprocess.STDOUT, creationflags=_mon.PRIORITY,
            env=dict(own_temp(os.path.join(_mon.WORK, 'temp_%d' % port)), **{OWNER: str(os.getpid())}))
    except BaseException:
        sink.close()
        raise
    return process, sink, tied(process)


#: How far a spare has come (`Spare._stands`): made; its warming begun; that over, and it is no good, or whole; ended.
COLD, BEGUN, FAILED, WHOLE, GONE = range(5)


class Spare:
    """One Renode ahead of its emulator: its ports claimed, its monitor answering once `up` is set and `ok`, and by
    then the head of a limb's script run - `lines`: the models loaded (`source`, `models.source_of`) and,
    where this host has the image, a first node's board built in reset, its console on `console` (`machine`)."""

    def __init__(self):
        self.port, self.monitor, self.console = free_port(), free_port(), free_port()
        self.lines, self.machine = [], False
        self.log = os.path.join(_mon.WORK, RUN_LOG % self.port)
        self.monitor_socket = None
        #: The Renode as it runs, None with none; what its models were loaded from.
        self.run: Run | None = None
        self.source = None
        self.up, self._stands = threading.Event(), Forward(COLD)
        self._lock = threading.Lock()

    @property
    def process(self):
        """The process of its Renode, None with none."""
        return None if self.run is None else self.run.process

    @property
    def ok(self):
        """Whether it came up whole and has not been ended."""
        return self._stands.at == WHOLE

    @property
    def gone(self):
        """Whether it has been ended."""
        return self._stands.at == GONE

    def warm(self):
        """Started, waited on till its monitor answers, the models loaded and their assembly kept. Ended meanwhile
        (`end` - a page left, a terminal closed as it came up) it stops where it is: the Renode it waits on is its
        own name for it, the spare's being taken back by then - read there, a thread died on None. Once a spare, and none
        of one ended: begun again, a second Renode was started over the first, which ran on unheld."""
        if not self._stands.come(BEGUN):
            return
        came = FAILED
        try:
            started = Run(*spawned(self.port, self.monitor, self.log, ports=(self.console,)))
            process = started.process
            with self._lock:
                self.run = started
            if self.gone:
                self.end()
                return
            deadline = time.perf_counter() + _mon.READY_S
            _mon.listening(self.log, process, deadline)
            while True:
                try:
                    _mon.send_command(self, 'version')
                    break
                except OSError:
                    if self.gone or process.poll() is not None or time.perf_counter() > deadline:
                        return
                    time.sleep(_mon.POLL_S)
            head = _mon.limb_head(_mon.ELF)
            lines = head + (_mon.node_board(1, self.console) if os.path.exists(_mon.ELF) else [])
            ahead = os.path.join(_mon.WORK, AHEAD_SCRIPT % self.port)
            with open(ahead, 'w', encoding='utf-8') as f:
                f.write('\n'.join(lines) + '\n')
            _mon.send_command(self, 'include %s' % renode_path(ahead))
            models.kept(self.port, lines)
            self.machine = len(lines) > len(head)
            self.lines, self.source = lines, models.source_of(lines)
            if not self.machine or 'node1' in _mon.send_command(self, 'mach'):
                came = WHOLE
        except (OSError, RuntimeError):
            pass
        finally:
            self._stands.come(came)
            with self._lock:
                # A command sent as the spare ended opened its monitor anew: closed here, as `end` would have.
                if self.gone:
                    _mon.hung_up(self)
            self.up.set()

    def ready(self, source):
        """Whether the spare came up whole, lives, and holds the models of `source`: waited on till it is up."""
        return (self.up.wait(_mon.READY_S) and self.ok and self.source == source
                and self.process is not None and self.process.poll() is None)

    def end(self):
        """The spare's Renode ended, the ports and the work kept: the emulator that took the spare starts a Renode there.
        Whoever waits for it to come up waits no more."""
        self._stands.come(GONE)
        self.up.set()
        with self._lock:
            run, self.run = self.run, None
            _mon.hung_up(self)
        if run is not None:
            run.end()

    def stop(self):
        """Ended, and what it left in WORK swept with its ports' claims."""
        self.end()
        swept(_mon.WORK, self.port, None, (self.monitor, self.console))
        with contextlib.suppress(OSError):
            os.remove(self.log)


def start(count):
    """The spares brought to `count`, each new one coming up on a thread of its own; how many it started. None
    where no Renode is on this host."""
    if find_renode() is None:
        return 0
    with _LOCK:
        fresh = [Spare() for _ in range(max(0, int(count) - len(SPARES)))]
        SPARES.extend(fresh)
        if fresh and not ONCE['atexit']:
            # No job ties a child everywhere, and a terminal that returns leaves through here.
            atexit.register(stop)
            ONCE['atexit'] = True
    for spare in fresh:
        threading.Thread(target=spare.warm, name='renode-spare', daemon=True).start()
    return len(fresh)


def take():
    """A spare, one that is up before one still coming, or None: no longer the pool's, its taker ends it."""
    with _LOCK:
        if not SPARES:
            return None
        spare = next((s for s in SPARES if s.up.is_set() and s.ok), SPARES[0])
        SPARES.remove(spare)
        return spare


def waiting():
    """How many spares none has taken."""
    with _LOCK:
        return len(SPARES)


def spare_pids():
    """Live OS PIDs of unclaimed spare Renode processes held in `SPARES`."""
    with _LOCK:
        return frozenset(proc.pid for s in SPARES
                         if (proc := s.process) is not None and proc.poll() is None)


def trim(keep):
    """Keep at most `keep` unclaimed spares (ready ones first); stop and sweep the excess."""
    keep_n = max(0, int(keep))
    with _LOCK:
        if len(SPARES) <= keep_n:
            return 0
        ready = [s for s in SPARES if s.up.is_set() and s.ok]
        warming = [s for s in SPARES if not (s.up.is_set() and s.ok)]
        ordered = ready + warming
        SPARES[:] = ordered[:keep_n]
        excess = ordered[keep_n:]
    if len(excess) > 1:
        from concurrent.futures import ThreadPoolExecutor
        with ThreadPoolExecutor(max_workers=len(excess)) as pool:
            for future in [pool.submit(spare.stop) for spare in excess]:
                future.result()
    else:
        for spare in excess:
            spare.stop()
    with contextlib.suppress(ImportError):
        from terminal.ui import renodes
        renodes.invalidate()
    return len(excess)


def stop():
    """Every spare none took ended and swept, counted."""
    with _LOCK:
        spares, SPARES[:] = list(SPARES), []
    for spare in spares:
        spare.stop()
    return len(spares)
