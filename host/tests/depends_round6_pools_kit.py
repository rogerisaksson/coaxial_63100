"""Round-6 regression checks for the native worker pools: forks, two callers, bounds, locks, layout."""
import ctypes
import os
import sys
import threading
import time

from tools.dev.job_limit import bounded

#: The longest a pooled call, a forked child or a second caller is waited for, s by hand - in a relay's job what is
#: left of its limit (`job_limit.bounded`): each is milliseconds where the pools are sound and the host idle - two
#: callers' 400 passes each through the one stage thread hand the interpreter over some 800 times, the longer the more
#: loaded the host -, and forever where one hangs.
WAIT_S = 2.5
#: How long a pass must stay blocked behind its rotor's held lock to count as held out, s.
HELD_S = 0.05
#: Passes each of two threads asks of the one stage thread.
PASSES = 400
#: Two of the stand-in's drive slots, the highest: free unless a process holds every one.
SLOTS = (62, 63)
#: A stand-in drive's period, s (50 kHz).
TS = 1.0 / 50000.0
#: A cache line, bytes (WORLD_DRIVE_LINE).
LINE = 64
#: `mppi.h`'s widths: a state, a step's reference, the constants' and the weights' counts rounded up.
MPPI_X, MPPI_REF, MPPI_WIDE = 18, 17, 64
#: Rollouts enough for a pooled batch (MPPI_MIN_BATCH) and their steps.
MPPI_N, MPPI_H = 64, 2
#: A picture's side that is pooled (16384 pixels), its fixed point's bits and how much finer its areas are.
EPI_SIDE, EPI_BITS, EPI_FINE = 128, 4, 2
#: A cost no rollout returns: what a refused batch leaves.
UNTOUCHED = -1.0

_STAGE = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_void_p)


def _forked(work):
    """Whether `work()` is true in a forked child inside WAIT_S; None on a host without fork."""
    import signal
    import warnings
    if sys.platform == 'win32':
        return None
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', DeprecationWarning)
        pid = os.fork()
    if pid == 0:
        code = 1
        try:
            code = 0 if work() else 1
        finally:
            os._exit(code)
    until = time.monotonic() + bounded(WAIT_S)
    while time.monotonic() < until:
        done, status = os.waitpid(pid, os.WNOHANG)
        if done:
            return os.WIFEXITED(status) and os.WEXITSTATUS(status) == 0
        time.sleep(0.005)
    os.kill(pid, signal.SIGKILL)
    os.waitpid(pid, 0)
    return False


def _fork_check(report, name, work):
    """`work` once here, so the pool's threads run, then in a forked child that holds none of them."""
    first = bool(work())
    child = _forked(work)
    if child is None:
        report.check('%s survives a fork' % name, first, 'POSIX only')
        return
    report.check('%s survives a fork: the child starts threads of its own' % name, first and child,
                 'parent %s, child %s' % (first, child))


def _mppi_batch(lib, n, nc, ns):
    """A batch of `n` rollouts with `nc` contacts, `ns` of them skimmed, in a buffer that holds two: its costs."""
    dbl = ctypes.c_double
    x0 = (dbl * MPPI_X)(*([0.0] * 6 + [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0] + [0.0] * 3))
    u = (dbl * (n * MPPI_H * 4))()
    ref = (dbl * (MPPI_H * MPPI_REF))()
    consts = (dbl * MPPI_WIDE)(*([1.0] * MPPI_WIDE))
    contacts = (dbl * 10)()
    rest = (dbl * 3)()
    weights = (dbl * MPPI_WIDE)(*([1.0] * MPPI_WIDE))
    u0 = (dbl * 4)()
    wind = (dbl * 3)()
    cost = (dbl * n)(*([UNTOUCHED] * n))
    lib.mppi_plane_costs_parallel(x0, u, ref, consts, contacts, nc, ns, rest, 0, weights, u0, n, MPPI_H, 0.01, 1.0,
                                  wind, cost)
    return bytes(cost)


def _check_mppi(report):
    from tools.cores import mppi
    lib = mppi.library()
    left = bytes((ctypes.c_double * 8)(*([UNTOUCHED] * 8)))
    told = _mppi_batch(lib, 8, 2, 1)
    refused = _mppi_batch(lib, 8, 1, 2)
    report.check('mppi refuses more skimmed points than contacts and costs a batch that has them',
                 refused == left and told != left, (refused == left, told != left))
    whole = _mppi_batch(lib, MPPI_N, 2, 1)
    _fork_check(report, "mppi's pool", lambda: _mppi_batch(lib, MPPI_N, 2, 1) == whole)


def _epi(lib, height, width, fine):
    """`vs_epi_from_d` on rays that fall on no picture: (its place table, its weight table), -1 where left."""
    npix = height * width
    d = (ctypes.c_double * (3 * npix))()
    v = (ctypes.c_int64 * npix)()
    u = (ctypes.c_int64 * npix)()
    on = (ctypes.c_uint8 * npix)()
    at4 = (ctypes.c_int32 * (4 * npix))(*([-1] * (4 * npix)))
    wt4 = (ctypes.c_int32 * (4 * npix))(*([-1] * (4 * npix)))
    lib.vs_epi_from_d(ctypes.addressof(d), height, width, 100.0, EPI_BITS, fine, ctypes.addressof(v),
                      ctypes.addressof(u), ctypes.addressof(on), ctypes.addressof(at4), ctypes.addressof(wt4))
    return list(at4), list(wt4)


def _check_vision(report):
    import numpy as np
    from tools.cores import vision
    lib = vision.library()
    if lib is None:
        return
    # 50001 areas each way: more of them than an int32 place tells apart, with no product past an int32 before
    wide = 50000
    at4, _wt4 = _epi(lib, 2, 2, wide)
    wrapped = vision.epi_from_d(np.zeros((2, 2, 3)), 2, 2, 100.0, EPI_BITS, wide)
    report.check('vision.epi_from_d refuses a finer picture whose areas overflow its int32 places',
                 at4 == [-1] * 16 and wrapped is None, (at4[:4], wrapped is None))
    # fine * height is past an int32 here while the areas, fine + 1 by 1, are not: widened before it is multiplied
    tall = 2 ** 30 + 5
    at4, wt4 = _epi(lib, 2, 1, tall)
    one = (1 << EPI_BITS) ** 2
    report.check('vision.epi_from_d widens fine * height before the product',
                 at4 == [0, 0, 0, 0, 1, 1, 1, 1] and wt4 == [one, one, 0, 0, 0, 0, 0, 0], (at4, wt4))
    whole = _epi(lib, EPI_SIDE, EPI_SIDE, EPI_FINE)
    _fork_check(report, "vision's pool", lambda: _epi(lib, EPI_SIDE, EPI_SIDE, EPI_FINE) == whole)


class _Lock:

    """A rotor's lock that tells when it is taken and given, and whether the workers' lock was held then."""

    def __init__(self, slot, told, pool):
        self.slot, self.told, self.pool, self.lock = slot, told, pool, threading.RLock()

    def acquire(self):
        try:
            self.lock.acquire()
        finally:
            self.told.append(('taken', self.slot, self.pool.locked()))

    def release(self):
        self.told.append(('given', self.slot, self.pool.locked()))
        self.lock.release()


class _Named:

    """A bare object of the attributes given."""

    def __init__(self, **named):
        self.__dict__.update(named)


def _check_drives(report):
    from tools.cores import stand
    lib = stand.library()
    first, second = (lib.world_drive_law(k) for k in (0, 1))
    report.check("a stand-in drive's slot begins and ends a cache line",
                 first % LINE == 0 and (second - first) % LINE == 0, (first % LINE, second - first))
    told = []
    for slot in SLOTS:
        lib.world_drive_init(slot, TS)
    # asked highest slot first: the locks are still taken lowest first
    rotors = [{'slot': slot, 'cut': False, 'ask': 0.0, 'pairs': 1.0, 'angle': 0.0,
               'rig': _Named(gates=_Named(off=lambda: None),
                             board=_Named(drive=_Named(_lock=_Lock(slot, told, stand.DRIVES_LOCK))))}
              for slot in reversed(SLOTS)]
    stand.drives_pass(rotors, 1, TS, {})
    low, high = SLOTS
    report.check("drives_pass holds each rotor's own lock, lowest slot first, before the workers' lock",
                 told[:2] == [('taken', low, False), ('taken', high, False)]
                 and sorted(told[2:]) == [('given', low, False), ('given', high, False)], told)
    held = rotors[0]['rig'].board.drive._lock.lock
    done = threading.Event()

    def _pass():
        stand.drives_pass(rotors, 1, TS, {})
        done.set()

    with held:
        thread = threading.Thread(target=_pass, daemon=True)
        thread.start()
        early = done.wait(HELD_S)
    late = done.wait(bounded(WAIT_S))
    report.check("drives_pass waits out a rotor's second thread that holds the rotor's lock",
                 not early and late, (early, late))

    def _both():
        tripped = (ctypes.c_uint32 * 2)()
        out = (ctypes.c_double * 10)()
        lib.world_drives_pass(stand.Drives((ctypes.c_int * 2)(*SLOTS), (ctypes.c_uint8 * 2)(1, 1), (ctypes.c_uint8 * 2)(1, 1),
                                           (ctypes.c_float * 2)(), out, tripped), 2, 1)
        return True

    _fork_check(report, "the stand-in drives' worker pool", _both)


def _two_callers(lib, stage, counts, passes, release=None):
    """Two threads' `passes` each on the one stage thread - where `release` is given, the second asking while the
    first's stage is held, freed HELD_S on -: (whether both ended, each one's passes found apart, the s they were
    waited for)."""
    apart, asked = [0, 0, 0], threading.Event()
    ended = [threading.Event(), threading.Event()]

    def _caller(k):
        for _ in range(passes):
            was = counts[k]
            if not lib.wbh_world_ahead(stage, None, k):
                counts[k] += 1          # not begun: the caller's own, inline
            asked.set()
            lib.wbh_world_behind()
            apart[k] += counts[k] != was + 1
        ended[k - 1].set()

    threading.Thread(target=_caller, args=(1,), daemon=True).start()
    asked.wait(bounded(WAIT_S))
    threading.Thread(target=_caller, args=(2,), daemon=True).start()
    if release is not None:
        time.sleep(HELD_S)
        release.set()
    wait_s = bounded(WAIT_S)
    until = time.monotonic() + wait_s
    both = all(e.wait(max(0.0, until - time.monotonic())) for e in ended)
    return both, apart[1:], wait_s


def _check_stage(report):
    from tools.cores import world as c_world
    lib = c_world.typed()
    counts = [0, 0, 0, 0]               # a caller's stages run, by the number it asks them on: none asks on 0
    release = threading.Event()

    def _stage(_model, data):
        if data == 1:
            release.wait(bounded(WAIT_S))   # the first caller's: held until the second has asked, then never again
        counts[data] += 1

    held = _STAGE(_stage)
    stage = ctypes.cast(held, ctypes.c_void_p).value
    both, apart, wait_s = _two_callers(lib, stage, counts, 1, release)
    report.check("a second caller asking while the first's stage runs: both stages run, each joined by its caller",
                 both and apart == [0, 0] and counts[1:3] == [1, 1],
                 ('both ended %s, waited for %.0f s at the most' % (both, wait_s), apart, counts[1:3]))
    release.set()
    if not both:
        return                          # a caller hung on the stage: nothing more may be asked of it
    both, apart, wait_s = _two_callers(lib, stage, counts, PASSES)
    report.check("two threads' stages on the one stage thread each run once and are joined by their own caller",
                 both and apart == [0, 0] and counts[1:3] == [PASSES + 1, PASSES + 1],
                 ('both ended %s, waited for %.0f s at the most' % (both, wait_s), apart, counts[1:3]))
    if not both:
        return

    def _alone():
        was = counts[3]
        asked = [lib.wbh_world_ahead(stage, None, 3), lib.wbh_world_ahead(stage, None, 3)]
        joined = [lib.wbh_world_behind(), lib.wbh_world_behind()]
        ran = counts[3] - was
        return (ran == 2 and joined == [1, 0]) if all(asked) else (asked == [0, 0] and joined == [0, 0])

    report.check('a stage asked twice by one caller is joined before the next and once after', _alone())
    _fork_check(report, "the robot's world's stage thread", _alone)


def test_round6_pools(report):
    """Verify the native pools' fork safety, the stage's two callers, bounds, lock order and cache-line layout."""
    from tools.cores import build as c_build
    if c_build.find_cc() is None:
        return
    _check_mppi(report)
    _check_vision(report)
    _check_drives(report)
    _check_stage(report)
