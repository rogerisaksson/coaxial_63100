"""Warm container pool for focus.relay across x86_64 and QEMU-ARM64 targets."""
from contextlib import suppress
from typing import Any
import os
import queue
import tempfile
import threading
import time

from tools.dev import arithmetic, bookings, engine_cache, ledger, linux, linux_cross, spread, warned
from tools.dev.job_limit import LIMIT
from tools.dev.suites_named import (AEROBAT, AERO_CORE, CI, CI_LEDGER, DEPENDS, HELICOPTER, LIBM, METACOMPILER_BUS,
                                    METACOMPILER_CRAFTS, METACOMPILER_JOINTS, METACOMPILER_SOLVER, MPPI_CORE,
                                    ORTHO_TEXTS, PLATFORM, PROTOCOL_DOC, SAYS, SE3_CORE, SE3_GRIP, SMART, VERIFIED,
                                    WIRE_REQUESTS, WIRE_SHAPES, WORKFLOW)
from tools.dev.suites_views import DRAWING, WARM_DRAWN

#: The suites that read the se3 core, the planner's, and those beside them that need no chain library.
SE3, MPPI = {SE3_CORE, SE3_GRIP}, {MPPI_CORE}
APART, FLOWN = {AERO_CORE, LIBM}, {AEROBAT, HELICOPTER}

#: Default QEMU processor flags for arm64 vector and streaming targets when `--cpu` is omitted.
ARM_CPUS = {'sve2': 'max,sve-default-vector-length=64',
            'sme2': 'max,sve-default-vector-length=64,sme-default-vector-length=64'}
#: Target presets `(arch, isa)` for `--container TARGET` and `linux.py --target TARGET`.
PRESETS = {'linux': ('amd64', None), 'amd64': ('amd64', None), 'x64': ('amd64', None),
           'avx': ('amd64', 'avx'), 'avx2': ('amd64', 'avx2'), 'avx512': ('amd64', 'avx512'),
           'arm64': ('arm64', None), 'sve2': ('arm64', 'sve2'), 'sme2': ('arm64', 'sme2')}
#: Pure-Python suites that build no shared C library in `build/hosttest`.
PURE_SUITES = frozenset({PLATFORM, WORKFLOW, CI, CI_LEDGER, VERIFIED, SMART,
                         DEPENDS,
                         WIRE_SHAPES, WIRE_REQUESTS, PROTOCOL_DOC, ORTHO_TEXTS,
                         METACOMPILER_CRAFTS, METACOMPILER_SOLVER,
                         METACOMPILER_JOINTS, METACOMPILER_BUS, SAYS})
#: Container batons a relay asks for unless told (`--jobs`), fewer where its suites or the room (`linux.room`) ask
#: fewer, and physical cores per native amd64 baton (one single-job baton per physical SMT core pair): as the native
#: relay's jobs, each waits its turn in the ledger and joins once its cores fit.
BATONS, BATON_CORES = 20, 1
#: How many turns of machine_detector's kernel a container's pace is told by, and an emulated arm64's; and the least
#: pace told, kernels a second.
PROBE_TURNS, PROBE_TURNS_ARM, LEAST_PACE = 3000, 400, 0.005
#: What a job over its limit ends with: `timeout`'s own code, then a shell's for SIGABRT and for SIGKILL (128 + the
#: signal); and the share of the limit a job has run, least, for such a code to be its limit's and not its own.
TIMED_OUT, LIMIT_SHARE = (124, 134, 137), 0.9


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
    """Warm container job environment: relay defaults, x86-64 OpenBLAS Nehalem pinning, and the relay's word that the
    eyes draw few frames where it holds one (`spread.FRAMES`)."""
    env = dict(linux.environment(info, arch, isa, cpu), CI='true',
               EDITABLE=info['editable'], DIRECTORY=info['directory'], GITLINKS=links,
               PYTHONIOENCODING='utf-8', PYTHONUNBUFFERED='1', PYTHONFAULTHANDLER='1',
               OPENBLAS_NUM_THREADS='1', COAXIAL_FALLBACK='simulated',
               **{name: os.environ[name] for name in (spread.FRAMES,) if name in os.environ})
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
    """Warm persistent runner containers fed as batons by `focus.relay`, sharing one C core build and one drawing of
    the robot: the first started before the relay runs, the others joining from the ledger's queue while it runs
    (`BATONS`)."""

    def __init__(self, target='linux', python=None, batons=None, arch=None, isa=None, cpu=None, suites=(),
                 *, float_cpus=False):
        self.arch, self.isa, self.cpu = resolved(target, arch, isa, cpu)
        self.python, self.batons, self.suites, self.float_cpus = python, batons, tuple(suites), float_cpus
        self.width, self.workdir, self.host = 1, '', {}
        self.client: Any = None
        self._free: queue.SimpleQueue = queue.SimpleQueue()
        self._slots: list = []
        self._made: list = []
        self._joining: list = []
        self._lock = threading.Lock()
        self._stop, self._built = threading.Event(), threading.Event()
        self._blobs: list = []
        self._aborted = False
        self._expected, self._entered, self._ended = None, 0, 0

    def __enter__(self):
        info = self._info = linux.workflow()
        minor = self.python or info['pythons'][0]
        if minor not in info['pythons']:
            raise SystemExit("linux: gate.yml's matrix is %s" % ', '.join(info['pythons']))
        self.client = client = linux.engine()
        try:
            for line in ledger.clean(client=client):
                print('linux: ' + line, flush=True)
            tag = linux.built(info, minor, arch=self.arch)
            found = linux.cores(client, tag)
            count = wanted(linux.room(client=client, arch=self.arch, cores=BATON_CORES, gb=bookings.WORKER_GB),
                           self.suites, self.batons)
            name = linux.repository()
            self.workdir = '%s/%s/%s' % (linux.WORK, name, name)
            tar, links = linux.tree('%s/%s' % (name, name))
            sets = linux.shaped(found, count, held=linux.busy(client),
                                cores=linux.ARM_CORES if self.arch == 'arm64' else BATON_CORES) or [sum(found)]
            self.env = environment(info, self.arch, self.isa, self.cpu, links=links, float_cpus=self.float_cpus)
            self._laid = minor, tag, found, tar, len(sets)
            first = self._booked(0, sets[0], say=lambda what: print('linux: ' + what, flush=True))
            owned = False
            try:
                self._joining = [threading.Thread(target=self._join, args=(idx, cpus), name='linux-r%d' % (idx + 1),
                                                  daemon=True) for idx, cpus in enumerate(sets[1:], 1)]
                for thread in self._joining:
                    thread.start()
                owned = True
                self._slots.append(self._started(0, sets[0], first))
            finally:
                if not owned:
                    first.__exit__(None, None, None)
            self.width = len(sets)
            self._held()
            self._warm()
            self.host = self._measure(self._slots[0][0], self._slots[0][3], self._slots[0][4])
            self._free.put(self._slots[0][0])
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def _held(self):
        """The robot's cores' target resolved in baton 0 before a core is built there, as the gate's step resolves it
        on its machine (`linux.HELD`), said, and every baton's from then on."""
        code, out = self._slots[0][0].exec_run(['bash', '-c', linux.HELD], workdir=self.workdir, environment=self.env,
                                               demux=True)
        told, said = (_decoded(part) for part in out or (b'', b''))
        if code != 0:
            raise RuntimeError(said[-800:])
        self.env[linux.ISA_VAR] = told.strip().rpartition('isa=')[2]
        print('linux: ' + (said.strip().splitlines() or [told.strip()])[-1].replace('::notice::', ''), flush=True)

    def _booked(self, idx, cpus, say=None):
        """Baton `idx`'s cores (its processors `cpus`) and `bookings.WORKER_GB`, waited for in the ledger's queue till
        they fit or the pool ends (`path` None)."""
        minor, _tag, found, _tar, _count = self._laid
        return ledger.reserved(sum(1 for core in found if core & cpus), bookings.WORKER_GB,
                               'linux-%s-r%d' % (minor, idx + 1), say=say, stop=self._stop).__enter__()

    def _started(self, idx, cpus, booking):
        """Baton `idx`'s container on its processors `cpus`, `booking` its cores: created, given the tree and set up -
        its slot `(container, online file, booking, cores, threads)` -, or what failed raised, all of it let go."""
        from docker.types import Mount
        minor, tag, found, tar, count = self._laid
        listed = ','.join(str(c) for c in range(cpus.bit_length()) if cpus >> c & 1)
        held_cores = sum(1 for core in found if core & cpus)
        online_path = None
        container = None
        try:
            with tempfile.NamedTemporaryFile('w', suffix='.online', delete=False,
                                             encoding='ascii', newline='\n') as online:
                online_path = online.name
                online.write(listed + '\n')
            container = self.client.containers.create(
                tag, ['sleep', 'infinity'], user=linux.USER, environment=self.env, working_dir=self.workdir,
                cpuset_cpus=listed, mem_limit=linux.MEMORY, memswap_limit=linux.MEMORY, shm_size=linux.SHM,
                mounts=[Mount(linux.ONLINE, online_path, type='bind', read_only=True)],
                labels={'coaxial.relay': str(os.getpid()), 'coaxial.tree': str(linux.REPO)})
            with self._lock:
                self._made.append(container)
                linux.LIVE.append(container)
                if self._stop.is_set():
                    raise RuntimeError('the relay ended')
            container.put_archive(linux.WORK, tar)
            container.start()
            code, out = container.exec_run(['bash', '-c', linux.SETUP], workdir=self.workdir, environment=self.env)
            if code != 0:
                raise RuntimeError(_decoded(out)[-800:])
            with self._lock:
                print('linux: relay baton %d/%d, Python %s, %s, processors %s (%d cores, %d threads), %s, waited %.0f s'
                      % (idx + 1, count, minor, tag, listed, held_cores, bin(cpus).count('1'), linux.MEMORY,
                         booking.waited), flush=True)
            return container, online_path, booking, held_cores, bin(cpus).count('1')
        except BaseException:
            self._dropped((container, online_path, booking))
            raise

    def _join(self, idx, cpus):
        """Baton `idx` while the relay runs: its turn waited for, started, given baton 0's `build/` and handed to the
        relay's batons; let go where the pool ends first or it fails (said) - and where every job of the relay has
        its baton already (`_spare`): joined past them, a baton stood idle, its cores booked, till a job ended."""
        booking = self._booked(idx, cpus)
        if booking.path is None:
            return
        slot = None
        try:
            slot = self._started(idx, cpus, booking)
            self._built.wait()
            for blob in self._blobs:
                slot[0].put_archive(self.workdir, blob)
            with self._lock:
                if self._stop.is_set():
                    raise RuntimeError('the relay ended')
                self._slots.append(slot)
        except BaseException as exc:
            if slot is not None:
                self._dropped(slot)
            if not isinstance(exc, Exception):
                raise
            if not self._stop.is_set():
                print('linux: relay baton %d left out: %s' % (idx + 1, str(exc)[-200:]), flush=True)
            return
        self._free.put(slot[0])
        self._spare()

    def _dropped(self, slot):
        """A baton's container removed, its processors' file and its booking let go."""
        container, online, booking = slot[:3]
        if container is not None:
            with suppress(Exception):
                container.remove(force=True)
            with self._lock:
                if container in linux.LIVE:
                    linux.LIVE.remove(container)
        if online is not None:
            with suppress(OSError):
                os.unlink(online)
        booking.__exit__(None, None, None)

    def expect(self, count):
        """The relay's `count` jobs, each counted as it enters the pool: once all have, the batons past those still
        running let go (`_spare`)."""
        with self._lock:
            self._expected, self._entered, self._ended = count, 0, 0

    def _spare(self):
        """Each baton past the relay's jobs still running let go, said - its cores back to the ledger while the last
        jobs run -, once every job of the relay has entered the pool (`expect`): its idle containers past the jobs in
        flight removed, a job waiting for one in flight too, and the batons still waiting their turn or joining giving
        it up where the jobs running all have theirs. Held to the pool's end, an emulated relay's six idle
        containers kept 24 cores booked 1 h 48 min while its last suite ran and the host's relay beside it waited."""
        gone = []
        with self._lock:
            if self._expected is None or self._entered < self._expected:
                return
            spare = len(self._slots) - (self._entered - self._ended)
            if spare >= 0:
                self._stop.set()
            while spare > 0:
                try:
                    container = self._free.get_nowait()
                except queue.Empty:
                    break
                if container is None:               # the pool ended (`abort`): its waiters' word kept for them
                    self._free.put(None)
                    break
                slot = next(s for s in self._slots if s[0] is container)
                self._slots.remove(slot)
                gone.append(slot)
                spare -= 1
            left = len(self._slots)
        for slot in gone:
            print('linux: relay baton %s let go, its %d cores back: the last jobs run on %d'
                  % (getattr(slot[0], 'name', slot[0]), slot[3], left), flush=True)
            self._dropped(slot)

    def _crossed(self, mods):
        """Whether `mods`' libraries were built crossed (`linux_cross`) into baton 0's `build/`: only for an emulated
        arm64 target of fixed flags (ARM_CPUS), on baton 0's own processors, each fault said and the pool's own
        build left to do it."""
        if self.arch != 'arm64' or self.isa not in ARM_CPUS:
            return False
        c0, say = self._slots[0][0], lambda what: print('linux: ' + what, flush=True)
        try:
            native = linux_cross.version(lambda argv: c0.exec_run(argv), 'gcc')
            base = linux.built(self._info, self._laid[0], arch=next(iter(linux.ARCHS)))
            blob = linux_cross.built(self.client, base, native, self._laid[3], self.workdir, self.env,
                                     c0.attrs.get('HostConfig', {}).get('CpusetCpus'), mods=mods, say=say)
            if blob is not None:
                c0.put_archive(self.workdir, blob)
            return blob is not None
        except (Exception, SystemExit) as exc:      # linux.built says an image it cannot build by SystemExit
            say('arm64 cores built where they run: crossed, %s' % str(exc)[-300:])
            return False

    def _warm(self):
        """Baton 0's C built (`_warm_c`) and the robot drawn (`_drawn`) before the relay's jobs, what each made kept for
        the batons that join (`_join`)."""
        try:
            self._blobs = [blob for blob in (self._warm_c(), self._drawn()) if blob is not None]
        finally:
            self._built.set()

    def _kept(self, folder):
        """Baton 0's `folder` of the tree as an archive, None where it cannot be read."""
        with suppress(Exception):
            bits, _ = self._slots[0][0].get_archive('%s/%s' % (self.workdir, folder))
            return b''.join(bits)
        return None

    def _warm_c(self):
        """Build shared C libraries once in baton 0, its `build/` kept (None where none is): built crossed where the
        target lets it (`_crossed`) - a lone baton too, its own builds under QEMU saved -, baton 0's warm-up then the
        cache's, timed and said."""
        crossing = self.arch == 'arm64' and self.isa in ARM_CPUS
        if (self.width < 2 and not crossing) or set(self.suites) <= PURE_SUITES:
            return None
        mods, s = [], set(self.suites)
        if not s or any(x not in PURE_SUITES | SE3 | MPPI | APART for x in s):
            mods.append('from tools.cores import wbc; wbc.library()')
        if not s or SE3 & s:
            mods.append('from tools.cores import se3; se3.library(False); se3.library(True)')
        if not s or (MPPI | FLOWN) & s:
            mods.append('from tools.cores import mppi; mppi.library()')
        if not mods:
            return None
        c0, crossed, started = self._slots[0][0], self._crossed(mods), time.monotonic()
        code, _ = c0.exec_run(['python', '-X', 'utf8', '-c', '; '.join(mods)], workdir=self.workdir + '/host',
                              environment=dict(self.env, PYTHONPATH=self.workdir + '/host'))
        print('linux: baton 1 warmed its C in %.1f s%s' % (time.monotonic() - started,
                                                          ', built crossed' if crossed else ''), flush=True)
        return self._kept('build') if code == 0 else None

    def _drawn(self):
        """The robot drawn once in baton 0 where a suite of the pool's draws it (`suites_views.WARM_DRAWN`), as a
        host's relay draws it (`run_tests._drawn`): out of every suite's timeout - cold in its suite, test_views_front's
        mechanism took 270 s and more of its 377. The drawing's `.cache` kept (None where none is), timed and said."""
        if self.suites and not set(self.suites) & set(WARM_DRAWN):
            return None
        started = time.monotonic()
        code, out = self._slots[0][0].exec_run(['python', '-X', 'utf8', '-c', DRAWING], workdir=self.workdir + '/host',
                                               environment=dict(self.env, PYTHONPATH=self.workdir + '/host'))
        print('linux: baton 1 drew the robot once in %.1f s%s' % (
            time.monotonic() - started, '' if code == 0 else ', its fault: ' + _decoded(out).strip()[-200:]), flush=True)
        return self._kept('.cache') if code == 0 and self.width > 1 else None

    def _measure(self, c0, held_cores, threads):
        """Measure container pace with a short probe so QEMU calibration stays under a few seconds."""
        turns = PROBE_TURNS_ARM if self.arch == 'arm64' else PROBE_TURNS
        probe = ('from tools.dev import machine_detector as m\n'
                 'm.work(40)\ndt = m.work(%d)\n'
                 'print("%%.6f|%%s|%%s" %% ((%d / m.TURNS) / max(dt, 1e-6), m.platform.machine(), m.processor()))\n'
                 % (turns, turns))
        code, out = c0.exec_run(['python', '-X', 'utf8', '-c', probe], workdir=self.workdir + '/host',
                                environment=dict(self.env, PYTHONPATH=self.workdir + '/host'))
        text = _decoded(out).strip().splitlines()
        pace_s, mach, proc = (text[-1].split('|', 2) + ['1.0', self.arch, self.arch])[:3] if code == 0 and text else (
            '1.0', self.arch, self.arch)
        pace = max(LEAST_PACE, float(pace_s))
        return {'runner': True, 'cores': held_cores, 'threads': threads, 'processor': proc,
                'machine': mach, 'system': 'Linux', 'width': self.width, 'pace': pace,
                'paces': {self.width: pace}}

    def __call__(self, job):
        """Run one `focus.Job` inside a warm container baton, the first free - waited for while the others join -:
        `(output, exit_code_or_None, elapsed)`."""
        if self._aborted:
            return '', 1, 0.0
        with self._lock:
            self._entered += 1
        self._spare()
        container = self._free.get()
        if container is None:                       # the pool ended while the job waited (`abort`)
            return '', 130, 0.0                     # known(a shell's code for SIGINT, 128 + 2)
        started = time.monotonic()
        cmd = list(job.argv)
        if job.timeout is not None:
            cmd = ['timeout', '-s', 'ABRT', '-k', '10s', '%.1fs' % job.timeout] + cmd
        env = dict(self.env, PYTHONPATH=self.workdir + '/host', PYTHONWARNINGS=warned.SHOWN,
                   **{LIMIT: str(job.timeout or '')})
        try:
            code, out = container.exec_run(cmd, workdir=self.workdir + '/host', environment=env)
            elapsed = time.monotonic() - started
            timed_out = job.timeout is not None and code in TIMED_OUT and elapsed >= LIMIT_SHARE * job.timeout
            return _decoded(out), (None if timed_out else code), elapsed
        except Exception as exc:
            if self._aborted:
                # known(a shell's code for SIGINT, 128 + 2)
                return '', 130, time.monotonic() - started
            return '%s: %s' % (type(exc).__name__, exc), 1, time.monotonic() - started
        finally:
            if not self._aborted:
                self._free.put(container)
                with self._lock:
                    self._ended += 1
                self._spare()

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
        client, self.client = self.client, None
        if client is not None:
            if self._made:
                engine_cache.dropped(client, self._laid[1])
            with suppress(Exception):
                client.close()
