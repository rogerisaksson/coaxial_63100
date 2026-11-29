"""Warm container pool for focus.relay across x86_64 and QEMU-ARM64 targets."""
from contextlib import suppress
import os
import queue
import tempfile
import threading
import time

from tools.dev import arithmetic, ledger, linux

#: Default QEMU processor flags for arm64 vector and streaming targets when `--cpu` is omitted.
ARM_CPUS = {'sve2': 'max,sve-default-vector-length=64',
            'sme2': 'max,sve-default-vector-length=64,sme-default-vector-length=64'}
#: Target presets `(arch, isa)` for `--container TARGET` and `linux.py --target TARGET`.
PRESETS = {'linux': ('amd64', None), 'amd64': ('amd64', None), 'x64': ('amd64', None),
           'avx': ('amd64', 'avx'), 'avx2': ('amd64', 'avx2'), 'avx512': ('amd64', 'avx512'),
           'arm64': ('arm64', None), 'sve2': ('arm64', 'sve2'), 'sme2': ('arm64', 'sme2')}
#: Pure-Python suites that build no shared C library in `build/hosttest`.
PURE_SUITES = frozenset({'test_platform.py', 'test_workflow.py', 'test_ci.py', 'test_verified.py', 'test_smart.py',
                         'test_depends.py',
                         'test_wire_shapes.py', 'test_wire_requests.py', 'test_protocol_doc.py', 'test_ortho_texts.py',
                         'test_metacompiler_crafts.py', 'test_metacompiler_solver.py', 'test_says.py'})
#: Container batons a relay asks for unless told (`--jobs`), fewer where its suites or the room (`linux.room`) ask
#: fewer: as the native relay's jobs, each waits its turn in the ledger and joins once its cores fit - the first
#: however long it takes, so a company of relays shares the machine and none is left without a processor.
BATONS = 8


def wanted(cap, suites, told=None):
    """The container batons a relay asks for: `told` (`--jobs`), else BATONS, fewer where its `suites` (a sharded one
    four, none all) ask fewer; no more than the room `cap` (`linux.room`) holds, one at least."""
    from tools.dev.suites import SHARDED
    demand = sum(4 if s in SHARDED else 1 for s in suites) if suites else cap
    return max(1, min(cap, told or min(demand, BATONS)))


def resolved(target=None, arch=None, isa=None, cpu=None):
    """`(arch, isa, cpu)` resolved from preset `target` (`PRESETS`) and explicit overrides."""
    if target is not None:
        if target not in PRESETS:
            raise SystemExit('linux: unknown target %s (choose from %s)' % (target, ', '.join(PRESETS)))
        preset_arch, preset_isa = PRESETS[target]
        arch = arch or preset_arch
        isa = isa or preset_isa
    elif arch is None and isa in ARM_CPUS:
        arch = 'arm64'
    arch = arch or next(iter(linux.ARCHS))
    if arch not in linux.ARCHS:
        raise SystemExit('linux: unknown arch %s (choose from %s)' % (arch, ', '.join(linux.ARCHS)))
    if cpu and arch == next(iter(linux.ARCHS)):
        raise SystemExit('linux: --cpu is the emulated processor of an --arch arm64 image')
    if arch == 'arm64' and cpu is None and isa in ARM_CPUS:
        cpu = ARM_CPUS[isa]
    return arch, isa, cpu


def environment(info, arch, isa, cpu, links='', float_cpus=False):
    """Warm container job environment: relay defaults and x86-64 OpenBLAS Nehalem pinning."""
    env = dict(linux.environment(info, arch, isa, cpu), CI='true',
               EDITABLE=info['editable'], DIRECTORY=info['directory'], GITLINKS=links,
               PYTHONIOENCODING='utf-8', PYTHONUNBUFFERED='1', PYTHONFAULTHANDLER='1',
               OPENBLAS_NUM_THREADS='1', COAXIAL_FALLBACK='simulated')
    if arch == next(iter(linux.ARCHS)):
        env.setdefault('OPENBLAS_CORETYPE', arithmetic.CORE)
    if float_cpus:
        from machine.process.placed import FLOAT
        env[FLOAT] = '1'
    return env


def _decoded(out):
    """`exec_run`'s output decoded as UTF-8 text when `bytes`, else empty."""
    return out.decode('utf-8', 'replace') if isinstance(out, (bytes, bytearray)) else ''


class Pool:
    """Warm persistent runner containers fed as batons by `focus.relay`, sharing one C core build: the first started
    before the relay runs, the others joining from the ledger's queue while it runs (`BATONS`)."""

    def __init__(self, target='linux', python=None, batons=None, arch=None, isa=None, cpu=None, suites=(),
                 float_cpus=False):
        self.arch, self.isa, self.cpu = resolved(target, arch, isa, cpu)
        self.python, self.batons, self.suites, self.float_cpus = python, batons, tuple(suites), float_cpus
        self.width, self.workdir, self.host = 1, '', {}
        self._free: queue.SimpleQueue = queue.SimpleQueue()
        self._slots: list = []
        self._made: list = []
        self._joining: list = []
        self._lock = threading.Lock()
        self._stop, self._built = threading.Event(), threading.Event()
        self._blob = None
        self._aborted = False

    def __enter__(self):
        info = linux.workflow()
        minor = self.python or info['pythons'][0]
        if minor not in info['pythons']:
            raise SystemExit("linux: gate.yml's matrix is %s" % ', '.join(info['pythons']))
        self.client = client = linux.engine()
        for line in ledger.clean(client=client):
            print('linux: ' + line, flush=True)
        tag = linux.built(info, minor, arch=self.arch)
        found = linux.cores(client, tag)
        count = wanted(linux.room(client=client, arch=self.arch), self.suites, self.batons)
        name = linux.repository()
        self.workdir = '/home/%s/work/%s/%s' % (linux.USER, name, name)
        tar, links = linux.tree('%s/%s' % (name, name))
        sets = linux.shaped(found, count, held=linux.busy(client),
                            cores=linux.ARM_CORES if self.arch == 'arm64' else 0) or [sum(found)]
        self.env = environment(info, self.arch, self.isa, self.cpu, links=links, float_cpus=self.float_cpus)
        self._laid = minor, tag, found, tar, len(sets)
        try:
            first = self._booked(0, sets[0], say=lambda what: print('linux: ' + what, flush=True))
            self._joining = [threading.Thread(target=self._join, args=(idx, cpus), name='linux-r%d' % (idx + 1),
                                              daemon=True) for idx, cpus in enumerate(sets[1:], 1)]
            for thread in self._joining:
                thread.start()
            self._slots.append(self._started(0, sets[0], first))
            self.width = len(sets)
            self._warm_c()
            self.host = self._measure(self._slots[0][0], self._slots[0][3], self._slots[0][4])
            self._free.put(self._slots[0][0])
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def _booked(self, idx, cpus, say=None):
        """Baton `idx`'s cores (its processors `cpus`) and BOOKED_GB, waited for in the ledger's queue till they fit or
        the pool ends (`path` None)."""
        minor, _tag, found, _tar, _count = self._laid
        return ledger.reserved(sum(1 for core in found if core & cpus), linux.BOOKED_GB,
                               'linux-%s-r%d' % (minor, idx + 1), say=say, stop=self._stop).__enter__()

    def _started(self, idx, cpus, booking):
        """Baton `idx`'s container on its processors `cpus`, `booking` its cores: created, given the tree and set up -
        its slot `(container, online file, booking, cores, threads)` -, or what failed raised, all of it let go."""
        from docker.types import Mount
        minor, tag, found, tar, count = self._laid
        listed = ','.join(str(c) for c in range(cpus.bit_length()) if cpus >> c & 1)
        held_cores = sum(1 for core in found if core & cpus)
        online = tempfile.NamedTemporaryFile('w', suffix='.online', delete=False, encoding='ascii', newline='\n')
        online.write(listed + '\n')
        online.close()
        container = None
        try:
            container = self.client.containers.create(
                tag, ['sleep', 'infinity'], user=linux.USER, environment=self.env, working_dir=self.workdir,
                cpuset_cpus=listed, mem_limit=linux.MEMORY, memswap_limit=linux.MEMORY, shm_size=linux.SHM,
                mounts=[Mount(linux.ONLINE, online.name, type='bind', read_only=True)],
                labels={'coaxial.relay': str(os.getpid()), 'coaxial.tree': str(linux.REPO)})
            with self._lock:
                self._made.append(container)
                linux.LIVE.append(container)
                if self._stop.is_set():
                    raise RuntimeError('the relay ended')
            container.put_archive('/home/%s/work' % linux.USER, tar)
            container.start()
            code, out = container.exec_run(['bash', '-c', linux.SETUP], workdir=self.workdir, environment=self.env)
            if code != 0:
                raise RuntimeError(_decoded(out)[-800:])
            with self._lock:
                print('linux: relay baton %d/%d, Python %s, %s, processors %s (%d cores, %d threads), %s, waited %.0f s'
                      % (idx + 1, count, minor, tag, listed, held_cores, bin(cpus).count('1'), linux.MEMORY,
                         booking.waited), flush=True)
            return container, online.name, booking, held_cores, bin(cpus).count('1')
        except BaseException:
            self._dropped((container, online.name, booking))
            raise

    def _join(self, idx, cpus):
        """Baton `idx` while the relay runs: its turn waited for, started, given baton 0's `build/` and handed to the
        relay's batons; let go where the pool ends first or it fails (said)."""
        booking = self._booked(idx, cpus)
        if booking.path is None:
            return
        slot = None
        try:
            slot = self._started(idx, cpus, booking)
            self._built.wait()
            if self._blob is not None:
                slot[0].put_archive(self.workdir, self._blob)
            with self._lock:
                if self._stop.is_set():
                    raise RuntimeError('the relay ended')
                self._slots.append(slot)
        except Exception as exc:
            if slot is not None:
                self._dropped(slot)
            if not self._stop.is_set():
                print('linux: relay baton %d left out: %s' % (idx + 1, str(exc)[-200:]), flush=True)
            return
        self._free.put(slot[0])

    def _dropped(self, slot):
        """A baton's container removed, its processors' file and its booking let go."""
        container, online, booking = slot[:3]
        if container is not None:
            with suppress(Exception):
                container.remove(force=True)
            with self._lock:
                if container in linux.LIVE:
                    linux.LIVE.remove(container)
        with suppress(OSError):
            os.unlink(online)
        booking.__exit__(None, None, None)

    def _warm_c(self):
        """Build shared C libraries once in baton 0, its `build/` kept for the batons that join (`_join`)."""
        try:
            if self.width < 2 or set(self.suites) <= PURE_SUITES:
                return
            mods, s = [], set(self.suites)
            if not s or any(x not in PURE_SUITES | {'test_se3_core.py', 'test_se3_grip.py', 'test_mppi_core.py',
                                                    'test_aero_core.py', 'test_libm.py'} for x in s):
                mods.append('from tools.cores import wbc; wbc.library()')
            if not s or {'test_se3_core.py', 'test_se3_grip.py'} & s:
                mods.append('from tools.cores import se3; se3.library(False); se3.library(True)')
            if not s or {'test_mppi_core.py', 'test_aerobat.py', 'test_helicopter.py'} & s:
                mods.append('from tools.cores import mppi; mppi.library()')
            if not mods:
                return
            c0 = self._slots[0][0]
            code, _ = c0.exec_run(['python', '-X', 'utf8', '-c', '; '.join(mods)], workdir=self.workdir + '/host',
                                  environment=dict(self.env, PYTHONPATH=self.workdir + '/host'))
            if code != 0:
                return
            with suppress(Exception):
                bits, _ = c0.get_archive(self.workdir + '/build')
                self._blob = b''.join(bits)
        finally:
            self._built.set()

    def _measure(self, c0, held_cores, threads):
        """Measure container pace with a short probe so QEMU calibration stays under a few seconds."""
        turns = 400 if self.arch == 'arm64' else 3000
        probe = ('from tools.dev import machine_detector as m\n'
                 'm.work(40)\ndt = m.work(%d)\n'
                 'print("%%.6f|%%s|%%s" %% ((%d / m.TURNS) / max(dt, 1e-6), m.platform.machine(), m.processor()))\n'
                 % (turns, turns))
        code, out = c0.exec_run(['python', '-X', 'utf8', '-c', probe], workdir=self.workdir + '/host',
                                environment=dict(self.env, PYTHONPATH=self.workdir + '/host'))
        text = _decoded(out).strip().splitlines()
        pace_s, mach, proc = (text[-1].split('|', 2) + ['1.0', self.arch, self.arch])[:3] if code == 0 and text else (
            '1.0', self.arch, self.arch)
        pace = max(0.005, float(pace_s))
        return {'runner': True, 'cores': held_cores, 'threads': threads, 'processor': proc,
                'machine': mach, 'system': 'Linux', 'width': self.width, 'pace': pace,
                'paces': {self.width: pace}}

    def __call__(self, job):
        """Run one `focus.Job` inside a warm container baton, the first free - waited for while the others join -:
        `(output, exit_code_or_None, elapsed)`."""
        if self._aborted:
            return '', 1, 0.0
        container = self._free.get()
        if container is None:                       # the pool ended while the job waited (`abort`)
            return '', 130, 0.0
        started = time.monotonic()
        cmd = list(job.argv)
        if job.timeout is not None:
            cmd = ['timeout', '-s', 'ABRT', '-k', '10s', '%.1fs' % job.timeout] + cmd
        env = dict(self.env, PYTHONPATH=self.workdir + '/host')
        try:
            code, out = container.exec_run(cmd, workdir=self.workdir + '/host', environment=env)
            elapsed = time.monotonic() - started
            timed_out = job.timeout is not None and code in (124, 134, 137) and elapsed >= 0.9 * job.timeout
            return _decoded(out), (None if timed_out else code), elapsed
        except Exception as exc:
            if self._aborted:
                return '', 130, time.monotonic() - started
            return '%s: %s' % (type(exc).__name__, exc), 1, time.monotonic() - started
        finally:
            if not self._aborted:
                self._free.put(container)

    def abort(self):
        """Stop all warm containers immediately so in-flight `exec_run` calls return at once, the batons still waiting
        their turn give it up and the jobs waiting for a container end."""
        self._aborted = True
        with self._lock:
            self._stop.set()
            made = list(self._made)
        self._built.set()
        for container in made:
            with suppress(Exception):
                container.remove(force=True)
        for _ in range(self.width):
            self._free.put(None)

    def __exit__(self, *exc):
        self.abort()
        for thread in self._joining:
            thread.join()
        for slot in self._slots:
            self._dropped(slot)
        self._slots = []
