"""A portable C core built with the host's compiler into a shared library."""
import ctypes
import functools
import glob
import hashlib
import os
import re
import socket
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
import tempfile

from tools import REPO
from tools.cores import ccode, shelf
from tools.cores.ccode import headers
from tools.cores.compiler import CROSS, GCOV_VAR, ISA_VAR, find_cc
from tools.cores.kept_libs import OUT, laid, named, noted, placeless, pruned, said, told, used
from tools.dev import arithmetic

#: The compiler a Windows package holds, and the header and the library MuJoCo's package does.
MUJOCO_H, MUJOCO_DLL = 'mujoco.h', 'mujoco.dll'

# The warnings the firmware build puts on the portable cores; a call with no declaration in scope an error, as in
# every firmware target (MISRA C:2012 Rule 17.3, held by the compiler: docs/MISRA.md).
FLAGS = ['-std=c11', '-O1', '-Wall', '-Wextra', '-Wconversion', '-Wshadow', '-Werror=implicit-function-declaration']
#: An x86-64 Windows: MinGW's GCC lays a 32-byte vector on a stack it keeps at 16 (GCC PR 54412), an aligned move to it
#: a fault (rs_cell_finish at -O0, every second call); every vector move assembled unaligned, as fast where the data
#: is aligned. The x86 assembler's option: no other processor's takes it.
UNALIGNED = ['-Wa,-muse-unaligned-vector-move'] if os.name == 'nt' and arithmetic.machine() in arithmetic.X86 else []

#: The robot's cores' targets by name (COAXIAL_ISA), each one's flags: AVX over x86-64-v2 (a Sandy Bridge's),
#: FMA3 over AVX (`-mfma`, Piledriver/Haswell+), AVX2 as x86-64-v3, AVX-512 as x86-64-v4 (nothing contracted
#: implicitly: explicit `fma()` emits hardware FMA3/ARM FMA); SVE2 as Armv9-A, SME2 over Armv9.2-A - its generated
#: programs that call nothing streaming there (`framed.STREAMING`); a processor running them as isa.c reads it (`held`).
TARGETS = {'avx': ('-march=x86-64-v2', '-mavx'), 'fma3': ('-march=x86-64-v2', '-mavx', '-mfma'),
           'avx2': ('-march=x86-64-v3',), 'avx512': ('-march=x86-64-v4',),
           'sve2': ('-march=armv9-a',), 'sme2': ('-march=armv9.2-a+sme2',)}
#: The probe of which of them this processor runs.
ISA_C = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'isa.c')
#: A control group's processors' quota and its period, us, as Linux shows them in a container (`compile_workers`).
CPU_MAX = '/sys/fs/cgroup/cpu.max'
#: How often a waiter looks again for the library another thread of its process builds, and another process, s.
THREAD_POLL_S, PROCESS_POLL_S = 0.05, 0.2
#: How long a build's marker may say nothing and be its maker's still, between its making and its writing, s.
UNWRITTEN_S = 2.0
#: How many C sources a library has, least, to be compiled a source at a time, several at once (`build`): two, as one
#: compiler told them all takes them one after another - quick 6.1 s of one run, stand 5.9 s.
APART_FROM = 2


@functools.cache
def held(isa):
    """Whether this processor runs target `isa`, as the compiler's own runtime reads it (isa.c's isa_<name>): numpy's
    sets are what NPY_DISABLE_CPU_FEATURES leaves them - X86_V3 False on a processor that has it."""
    return bool(getattr(ctypes.CDLL(cached([ISA_C], [], 'isa')[0]), 'isa_' + isa)())


def native():
    """The compiler's flags for the robot's cores' target, nothing contracted: COAXIAL_ISA's (`TARGETS`) where it
    is set - one this processor runs, or the CROSS compiler's -, else this host's own instruction sets: -march=native on x86, -mcpu=native
    on ARM (clang's -march takes no native there), none on another processor; -ffp-contract=off with them - gcc's
    ISO C contracts nothing, clang's does within an expression, and a fused multiply-add is not numpy's bits."""
    isa, crossed = os.environ.get(ISA_VAR, ''), bool(os.environ.get(CROSS))
    if crossed and not isa:
        raise RuntimeError('%s builds for COAXIAL_ISA\'s processor, and none is set' % CROSS)
    if isa:
        if isa not in TARGETS:
            raise RuntimeError('COAXIAL_ISA=%s is none of the robot\'s targets: %s' % (isa, ', '.join(TARGETS)))
        if not crossed and not held(isa):
            raise RuntimeError('COAXIAL_ISA=%s is a target this processor does not run (isa.c)' % isa)
        return ('-ffp-contract=off',) + TARGETS[isa]
    flag = {'amd64': '-march=native', 'x86_64': '-march=native', 'arm64': '-mcpu=native',
            'aarch64': '-mcpu=native'}.get(arithmetic.machine())
    return ('-ffp-contract=off',) + (_own(flag) if flag else ())


#: Where the flags a host's own sets are built with are kept, by its compiler and its processor's sets; the
#: compiler's sets that mark an x86-64 level, the widest first, each with the robot's target of that level.
OWN, LEVELS = 'native_%s.flags', (('-mavx512f', 'avx512'), ('-mavx2', 'avx2'), ('-mavx', 'avx'))
#: The longest the compiler is given to say what native is, s: a tenth of a second on a desk.
OWN_S = 60.0


def _said(*argv):
    """What the compiler `argv` says, its words kept."""
    return subprocess.run(list(argv), capture_output=True, text=True, timeout=OWN_S, env=_cc_env())


@functools.lru_cache(maxsize=4)
def _own(flag):
    """The flags this host's own instruction sets are built with: `flag` (native) where its compiler takes that
    without a word, else the widest of the robot's x86-64 targets the compiler lists the processor's sets for.
    GCC 14 and 15 spell native on a processor with AVX10.1 as an option they then warn of themselves, in every
    core's build - and a core is built with no warning; none where the compiler refuses `flag` outright, its
    default sets (Arm's GCC for an arm64 Windows: "unknown value 'native' for '-mcpu'"). Asked of the compiler
    once a host, kept beside the libraries."""
    # Kept by the processor's sets alone: a process with no compiler - a child shown none - builds nothing, and
    # asks for the libraries by the flags they were built with.
    kept = os.path.join(OUT, OWN % hashlib.sha1(('%s %s' % (flag, host())).encode()).hexdigest()[:12])
    with suppress(OSError), open(kept, encoding='ascii') as f:
        return tuple(f.read().split())
    cc = find_cc()
    if cc is None or not os.path.isfile(cc):
        return (flag,)
    named = (flag,)
    with suppress(OSError, subprocess.SubprocessError):
        tried = _said(cc, flag, '-x', 'c', '-fsyntax-only', os.devnull)
        if tried.returncode:
            named = ()
        elif 'warning' in tried.stderr:
            on = {line.split()[0] for line in _said(cc, flag, '-Q', '--help=target').stdout.splitlines()
                  if line.rstrip().endswith('[enabled]')}
            named = next((TARGETS[isa] for mark, isa in LEVELS if mark in on), named)
        os.makedirs(OUT, exist_ok=True)
        part = '%s.%d' % (kept, os.getpid())
        with open(part, 'w', encoding='ascii') as f:
            f.write(' '.join(named))
        os.replace(part, kept)
    return named


#: With COAXIAL_GCOV set (tools/dev/cover.py), built for gcov: unoptimised, so a
#: line is a line, the counts beside the library.
GCOV = ['--coverage', '-O0']
#: A decision's conditions counted beside its lines, each shown to decide the outcome alone (MC/DC): gcc 14 on.
CONDITIONS = '-fcondition-coverage'


@functools.lru_cache(maxsize=4)
def conditioned(cc):
    """Whether compiler `cc` counts a decision's conditions (CONDITIONS)."""
    return subprocess.run([cc, CONDITIONS, '-x', 'c', '-fsyntax-only', os.devnull], capture_output=True).returncode == 0


def mujoco_headers():
    """('-isystem', the directory MuJoCo's headers are included from, their version a define), beside its package -
    wbc_world.c reads its data through them -, found without importing it; () where it is not installed. The
    version is the library's digest's (`cached`): the path is the same through a pull that moves MuJoCo's pin
    (host/requirements.txt), and a library built on the old headers would read the new one's data."""
    import importlib.util
    spec = importlib.util.find_spec('mujoco')
    roots = list(spec.submodule_search_locations or ()) if spec is not None else []
    found = sorted(h for r in roots for h in glob.glob(os.path.join(r, 'include', '**', MUJOCO_H), recursive=True))
    if not found:
        return ()
    with open(found[0], encoding='utf-8', errors='replace') as f:
        version = re.search(r'^#define\s+mjVERSION_HEADER\s+(\d+)', f.read(), re.M)
    return ('-isystem', os.path.dirname(os.path.dirname(found[0])),
            '-DMUJOCO_HEADER=%s' % (version.group(1) if version else ''))


def _link_only(arg):
    """Whether `arg` is a linker input/flag rather than a C compiler flag."""
    return arg.endswith(('.dll', '.lib', '.a', '.so')) or arg.startswith(('-l', '-L', '-Wl,'))


def _process_cpus():
    """Logical processors available to this process under OS CPU affinity."""
    affinity = getattr(os, 'sched_getaffinity', None)
    if affinity is not None:
        return len(affinity(0))
    if os.name == 'nt':
        from ctypes import wintypes
        proc_mask, sys_mask = ctypes.c_size_t(0), ctypes.c_size_t(0)
        k32 = ctypes.WinDLL('kernel32')
        k32.GetCurrentProcess.restype = wintypes.HANDLE
        k32.GetProcessAffinityMask.argtypes = [wintypes.HANDLE, ctypes.c_void_p, ctypes.c_void_p]
        k32.GetProcessAffinityMask.restype = wintypes.BOOL
        if k32.GetProcessAffinityMask(k32.GetCurrentProcess(), ctypes.byref(proc_mask), ctypes.byref(sys_mask)):
            if proc_mask.value:
                return bin(proc_mask.value).count('1')
    return os.cpu_count() or 1


def compile_workers(count):
    """Bound parallel C compiles to this process's CPU affinity and cgroup quota."""
    cpus = _process_cpus()
    try:
        with open(CPU_MAX, encoding='ascii') as f:
            quota, period = f.read().split()[:2]
        if quota != 'max' and int(period) > 0:
            cpus = min(cpus, max(1, int(quota) // int(period)))
    except (OSError, ValueError):
        pass
    return max(1, min(count, cpus))


def _cc_env():
    """Compiler environment without sanitizer `LD_PRELOAD` so `gcc` itself runs uninstrumented."""
    if 'LD_PRELOAD' not in os.environ:
        return None
    env = dict(os.environ)
    env.pop('LD_PRELOAD', None)
    return env


@functools.cache
def _compilers():
    """The gate every compiler this process runs passes, whichever thread asks: as many at once as its processors."""
    return threading.BoundedSemaphore(compile_workers(os.cpu_count() or 1))


def _ran(cc, args, env):
    """Compiler `cc` run on `args` in the environment `env`, what it says kept: through the process's gate, so `held`'s
    build threads, each a long program's sources at once (`_apart`), never run more compilers than processors."""
    with _compilers():
        return subprocess.run([cc] + args, env=env, capture_output=True, text=True, encoding='utf-8', errors='replace')


def _warned(done):
    """The warnings of a compiler's run that is `done`, the end of what it says raised where it refused."""
    if done.returncode != 0:
        raise RuntimeError(done.stderr.strip()[-2000:])
    return [l for l in (done.stderr or '').splitlines() if 'warning:' in l]


def _apart(cc, lib, sources, cflags, linked):
    """The warnings of `lib` built a source at a time under `cflags`, as many at once as `compile_workers` lets, and its
    objects put together under `linked`; every source compiled before the first refusal is raised."""
    cc_env = _cc_env()
    # what a scanner holds of the objects as they are let go is left: Windows removes no open file, and the library is laid
    with tempfile.TemporaryDirectory(prefix=os.path.splitext(os.path.basename(lib))[0] + '_', dir=OUT,
                                     ignore_cleanup_errors=True) as tmp:
        objs = [os.path.join(tmp, '%d.o' % i) for i in range(len(sources))]
        with ThreadPoolExecutor(max_workers=compile_workers(len(sources))) as pool:
            compiled = list(pool.map(lambda src, obj: _ran(cc, ['-c', '-o', obj, src] + cflags, cc_env), sources, objs))
        warnings = [l for done in compiled for l in _warned(done)]
        return warnings + _warned(_ran(cc, ['-shared', '-o', lib] + objs + linked, cc_env))


def _several(sources):
    """Whether `sources` are more than one C source, each a compiler's own work."""
    return len(sources) >= APART_FROM and all(s.endswith('.c') for s in sources)


def build(cc, sources, includes, name, extra=()):
    """(path, warnings) for a shared library, built fresh every run; `extra` flags after the
    firmware's. Where the sources are APART_FROM or more, all C, and no count is kept (GCOV), each is compiled on its
    own (`_apart`), what of `extra` is the linker's put to them once they are all."""
    os.makedirs(OUT, exist_ok=True)
    lib = os.path.join(OUT, name + ('.dll' if os.name == 'nt' else '.so'))
    flags = UNALIGNED + ([] if os.name == 'nt' else ['-fPIC', '-pthread'])    # a .so on Linux; mingw warns on it
    inc = [item for path in includes for item in ('-I', path)]
    gcov = (GCOV + [CONDITIONS] * conditioned(cc)) if os.environ.get(GCOV_VAR) else []
    extra = list(extra)
    if _several(sources) and not gcov:
        linked = [a for a in extra if _link_only(a)]
        san = [f for f in FLAGS + extra if f.startswith('-fsanitize')]
        return lib, _apart(cc, lib, sources, FLAGS + [a for a in extra if not _link_only(a)] + flags + inc,
                           flags + san + linked)
    return lib, _warned(_ran(cc, ['-shared', '-o', lib] + FLAGS + extra + sources + flags + inc + gcov, _cc_env()))


def host():
    """This host's processor by the instruction sets it has, as numpy probes them: a library built for them
    (`native`) is no other processor's, its digest this too."""
    import numpy as np
    sets = getattr(getattr(getattr(np, '_core', None), '_multiarray_umath', None), '__cpu_features__', {})
    return ','.join(sorted(k for k, on in sets.items() if on))


def beside(sources, includes):
    """`includes` and, after them, the folders of `sources` that are none of them: a quoted include is sought beside
    the file that names it before any -I, so a header there is the library's too (`cached`) - aero_bits.h, beside
    aero's sources and read by the robot's native board's build, was in no digest, and a change of it built
    nothing."""
    known = {os.path.normcase(os.path.abspath(d)) for d in includes}
    folders = dict.fromkeys(os.path.dirname(os.path.abspath(p)) for p in sources)
    return list(includes) + [d for d in folders if os.path.normcase(d) not in known]


def library_path(sources, includes, name, extra=(), heads=None):
    """Output shared-library path in `OUT` keyed by flags, host ISA, and the code of its sources and headers (`ccode.of`):
    one library for a tree reached by two paths, by two interpreters (`placeless`), or with a comment put right."""
    digest = hashlib.sha1(placeless(FLAGS + list(extra)).encode())
    digest.update(str(bool(os.environ.get(GCOV_VAR))).encode())
    digest.update(' '.join(UNALIGNED).encode())
    digest.update((host() if any(flag.endswith('=native') for flag in extra) else '').encode())
    for path in sources:
        digest.update(ccode.of(path))
    for forced in (flag for flag in extra if flag.endswith('.h') and os.path.isfile(flag)):     # -include's, in no folder
        digest.update(ccode.of(forced))
    digest.update(headers(beside(sources, includes)) if heads is None else heads)
    return os.path.join(OUT, '%s_%s%s' % (named(name), digest.hexdigest()[:12],
                                          '.dll' if os.name == 'nt' else '.so'))


def is_built(sources, includes, name, extra=(), heads=None):
    """Whether the cached shared library for `sources` and `includes` is already built on disk."""
    try:
        return laid(library_path(sources, includes, name, extra, heads))
    except OSError:
        return False


#: Guards `ACTIVE_MARKERS`: the libraries this process's threads build, each marker by the thread building it.
ACTIVE_LOCK = threading.RLock()
ACTIVE_MARKERS: dict[str, int] = {}
#: The compiler's warnings on each library this process built (`cached`), by its name: a core that drops them
#: still leaves them here for setup to say.
WARNED: dict[str, list[str]] = {}


def _forked():
    """In a forked child, whose only thread is the forking one: `ACTIVE_LOCK` free again unless that thread holds
    it, and the markers of the parent's other threads forgotten - their builds waited for by their files, as
    another process's are. Kept, a lock a thread of the parent's held at the fork held the child's first build for
    good, and a marker of one waited on a builder that is not there."""
    if not ACTIVE_LOCK._is_owned():  # pyright: ignore[reportAttributeAccessIssue]
        ACTIVE_LOCK._at_fork_reinit()  # pyright: ignore[reportAttributeAccessIssue]
    own = threading.get_ident()
    for marker in [m for m, builder in ACTIVE_MARKERS.items() if builder != own]:
        del ACTIVE_MARKERS[marker]


if sys.platform != 'win32':
    os.register_at_fork(after_in_child=_forked)


def cached(sources, includes, name, extra=(), heads=None):
    """(path, warnings) of a library built once for these sources', their headers' and the
    flags' bytes, shared by every process that asks - a stand-in opened in each of a gate's
    suites built it once -, a compiler sought only where none is built yet; built by one process
    at a time, the others waiting for it (`claimed`). `heads` its headers' bytes where a round of
    builds read them once (`headers`): read for each of the robot's law's 33 parts, 23 files a part in a
    thread beside its loop, they held its builds 0.63 s of its first second."""
    lib = library_path(sources, includes, name, extra, heads)
    if laid(lib) or not claimed(lib):
        used(lib)
        return lib, said(lib)
    marker = lib + '.building'
    try:
        if shelf.taken(lib):
            return lib, said(lib)
        cc = find_cc()
        if cc is None:
            raise RuntimeError('%s is C built on this host, and there is no C compiler here '
                               '(setup.ps1 installs one)' % name)
        began = time.monotonic()
        made, warnings = build(cc, sources, includes, '%s_%d_%d' % (named(name), os.getpid(), threading.get_ident()), extra)
        noted(lib, time.monotonic() - began)
        WARNED[name] = warnings
        told(lib, warnings)
        try:
            os.replace(made, lib)
        except OSError:
            return made, warnings           # another process's is there, loaded
        pruned(lib, named(name))
        shelf.put(lib)
        return lib, warnings
    finally:
        unmarked(marker)
        _left(marker)


def unmarked(marker):
    """`marker` gone, or left where a waiting process holds it open to read its pid: Windows
    removes no open file (WinError 32 crashed a suite as its library came). One left beside its
    library is read by none; one left by a failed build goes with its process (`claimed`)."""
    with suppress(OSError):
        os.remove(marker)


def _entered(marker):
    """Whether no thread of this process builds `marker`'s library, this one put down as the one that does."""
    with ACTIVE_LOCK:
        free = marker not in ACTIVE_MARKERS
        if free:
            ACTIVE_MARKERS[marker] = threading.get_ident()
    return free


def _left(marker):
    """`marker`'s library built by no thread of this process any more."""
    with ACTIVE_LOCK:
        ACTIVE_MARKERS.pop(marker, None)


def _made(marker, stamp):
    """Whether `marker` is made here, `stamp` in it from its first moment - a file of this thread's own linked to its
    name -, or made and then written where the file system links none; not where another's stands. What else fails is
    raised, this thread off the library's build."""
    tmp = '%s.%d.%d' % (marker, os.getpid(), threading.get_ident())
    try:
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write(stamp)
        try:
            os.link(tmp, marker)
        except (FileExistsError, PermissionError):
            return False
        except OSError:
            fd = os.open(marker, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
            try:
                f = os.fdopen(fd, 'w', encoding='utf-8')
            except BaseException:
                os.close(fd)
                raise
            with f:
                f.write(stamp)
        return True
    except (FileExistsError, PermissionError):
        return False
    except BaseException:
        _left(marker)
        raise
    finally:
        unmarked(tmp)


def _stamped(marker):
    """(the process, its host, when it was written) another's `marker` says, ('', '', 0.0) where none can be read."""
    try:
        written = os.path.getmtime(marker)
        with open(marker, encoding='utf-8') as f:
            pid, _at, host = f.read().partition('@')
    except OSError:
        return '', '', 0.0
    return pid, host, written


#: This host as a marker names it (`claimed`), off its sockets: `platform` asks Windows' WMI for it (layout_wmi_kit).
HOST = socket.gethostname()


def _nobodys(marker, pid, host, written):
    """Whether the process `pid` at `host` that wrote `marker` then builds no longer: this one, none of its threads
    building; another host's, none, or one ended - its writer, not its pid: a killed builder's pid given again to a
    later process held its waiters. One that says nothing yet is its maker's for UNWRITTEN_S."""
    from tools.dev.census import alive_since
    here = host == HOST and pid.isdigit()
    if here and int(pid) == os.getpid():
        with ACTIVE_LOCK:
            if marker not in ACTIVE_MARKERS:
                return True
    if not pid and written > 0.0 and (time.time() - written) < UNWRITTEN_S:
        return False
    return not here or not alive_since(int(pid), written)


def claimed(lib):
    """Whether this process is to build `lib`: its marker made here; else another's built it -
    waited for while that process lives - and False. The marker names its process and its host
    (pid@node): a pid is one host's alone - a container on this tree starts its python as pid 14
    like the last container's, and waited on the marker that one's death left as if its own -,
    so another host's marker, or one naming no process, is nobody's and goes."""
    os.makedirs(OUT, exist_ok=True)
    marker, stamp = lib + '.building', '%d@%s' % (os.getpid(), HOST)
    while True:
        if not _entered(marker):
            if laid(lib):
                return False
            time.sleep(THREAD_POLL_S)
            continue
        if _made(marker, stamp):
            if laid(lib):
                unmarked(marker)
                _left(marker)
                return False
            return True
        _left(marker)
        told = _stamped(marker)
        if laid(lib):
            return False
        if _nobodys(marker, *told):
            unmarked(marker)
        time.sleep(PROCESS_POLL_S)


#: A world run here: -O3 on this host's own instruction sets (`native`, the robot's cores' too: one set of them
#: for every loop's C) - an x86's roundss for floorf and nearbyintf, exact -; on Windows ucrt's fminf and fmaxf
#: inline (world_libm.h). The stand-in's drive period 448 -> 277 ns, its state the same bits at -O0 to -O3; the
#: robot's twenty native boards 2.03 -> 1.81 CPU s a wall s. Laid after `cached`: a target's probe (`held`) is
#: built by it.
FAST = (['-O3', '-fno-math-errno'] + list(native())
        + (['-include', os.path.join(REPO, 'world', 'inc', 'world_libm.h')] if os.name == 'nt' else []))


# setup.ps1's probe, before host/ is installed: winget's gcc is on PATH in new shells only.
if __name__ == '__main__':
    print(find_cc() or '')
