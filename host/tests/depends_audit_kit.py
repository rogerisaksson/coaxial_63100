"""Leak, deadlock, and C11 bounds regression tests for `test_depends.py`."""
import os
import sys
import tempfile
import time

from tools.dev.job_limit import bounded

#: A drawing's worker spawned and failing at its import, in kernels of `machine_detector.work` timed in the check's own
#: process, whose core the worker's start shares: 4.2 to 4.5 alone here, 14.1 to 20.7 with every hardware thread busy
#: (a start's many wakeups each wait on a loaded scheduler; a kernel's one run does not); the most of them times the
#: relay's margin on a suite's work (1.5, `runner`). A fixed 5 s failed once with the desk loaded by seven agents;
#: `machine_detector.paced` read a baton on an idle core of its own beside a relay, too short again. By hand; in a
#: relay's job what is left of its limit (`job_limit.bounded`).
FAILED_START_KERNELS = 20.7 * 1.5
#: A killed planner's process and its word of the crash, waited for, s by hand (`job_limit.bounded`).
KILLED_S, CRASH_TOLD_S = 2.0, 3.0


def _polls(call):
    """(`call()`, the times it slept - `time.sleep`, its polls -) as the interpreter's profile tells its calls."""
    slept = []

    def heard(_frame, event, arg):
        if event == 'c_call' and arg is time.sleep:
            slept.append(arg)

    was = sys.getprofile()
    sys.setprofile(heard)
    try:
        return call(), len(slept)
    finally:
        sys.setprofile(was)


def test_core_audit_leaks_deadlocks_and_regressor(report):
    """Regression coverage for `kept` cache leaks, `orders` 0-size reshape, `build_claimed.claimed` self-deadlock, and
    `cold` pipes."""
    import gc
    import platform
    import subprocess
    import warnings
    import numpy as np
    from terminal import cold, compiling
    from tools.cores import bodied, build_claimed, kept, orders

    # 1. kept.same handles NumPy scalars (`np.generic`) and kept.taken rebinds equal-content array guards.
    same_ok = (kept.same(np.int64(46), np.int64(46)) and not kept.same(np.int64(46), np.int64(47))
               and not kept.same(np.int64(46), np.int32(46)) and kept.same(np.float64(1.5), np.float64(1.5)))
    report.check('kept.same matches NumPy scalar values by dtype and bits', same_ok)

    def _guard_fn(x, tag):
        return x * float(tag[0])

    g1, g2 = np.array([3, 4], dtype=np.int64), np.array([3, 4], dtype=np.int64)
    p1 = bodied.on_args(_guard_fn, 'audit_guard', (0,))
    p2 = bodied.on_args(_guard_fn, 'audit_guard', (0,))
    try:
        c1 = p1.wait(np.array([2.0, 5.0]), g1)
        bucket = kept.HELD.get(kept.part_key(p1), [])
        n_before = len(bucket)
        c2 = p2.wait(np.array([2.0, 5.0]), g2)
        n_after = len(kept.HELD.get(kept.part_key(p1), []))
        no_vals = all(st.value is None for st in c1.prog.statements)
        same_out = np.array_equal(p1(np.array([2.0, 5.0]), g1), p2(np.array([2.0, 5.0]), g2))
        rebound_ok = (n_before == 1 and n_after == 1 and c1.cfn is c2.cfn and no_vals and same_out)
        report.check('kept.taken rebinds equal-content array guards without duplicating _HELD or keeping st.value',
                     rebound_ok, (n_before, n_after, no_vals, same_out))
    finally:
        kept.HELD.pop(kept.part_key(p1), None)

    # 2. orders.grouped handles 0-size contracted arrays without ValueError.
    z_a = np.zeros((4, 0, 10, 3), dtype=np.float64)
    z_b = np.zeros((4, 0, 10, 3), dtype=np.float64)
    z_out = orders.grouped(z_a, z_b, 1, 'seq', flat=True)
    report.check('orders.grouped handles 0-size contracted arrays without reshape ValueError',
                 z_out.shape == (4, 0, 10) and z_out.size == 0, z_out.shape)

    # 3. build_claimed.claimed recovers immediately from a stale same-PID marker (no self-deadlock spin): at its next look, a
    #    poll at the most - its own clock, the polls it sleeps (`_polls`).
    with tempfile.TemporaryDirectory() as top:
        fake_lib = os.path.join(top, 'stale_probe.dll')
        marker = fake_lib + '.building'
        with open(marker, 'w', encoding='utf-8') as f:
            f.write('%d@%s' % (os.getpid(), platform.node()))
        got_claim, polls = _polls(lambda: build_claimed.claimed(fake_lib))
        try:
            with build_claimed.ACTIVE_LOCK:
                in_active = marker in build_claimed.ACTIVE_MARKERS
        finally:
            build_claimed.unmarked(marker)
            with build_claimed.ACTIVE_LOCK:
                build_claimed.ACTIVE_MARKERS.pop(marker, None)
    report.check('build_claimed.claimed clears stale same-PID marker without self-deadlock',
                 got_claim and in_active and polls <= 1, (got_claim, in_active, '%d polls' % polls))

    # 4. cold.close_proc closes its process's pipe without ResourceWarning; compiling.stop is safe.
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always', ResourceWarning)
        proc = subprocess.Popen([sys.executable, '-X', 'utf8', '-c', 'print("0.5|TEST")'],
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        cold.close_proc(proc)
        closed_pipe = proc.stdout is None or proc.stdout.closed
        del proc
        gc.collect()
    res_warns = [w for w in caught if issubclass(w.category, ResourceWarning)]
    compiling.stop()
    report.check('cold.close_proc closes subprocess pipes cleanly with 0 ResourceWarnings',
                 closed_pipe and not res_warns, (closed_pipe, len(res_warns)))


def test_round2_audit_c11_bounds_comm_and_cleanup(report):
    """Verify Round-2 C11 bounds/loop guards, QP TLS/UAF safety, Session/Task/HostClock/wire cleanup, and Ahead fault safety."""
    import concurrent.futures
    import struct
    from types import SimpleNamespace
    import numpy as np
    from coaxial.acquire.record import Record
    from coaxial.acquire.task import Task
    from coaxial.comm import hostclock, wire
    from coaxial.comm.session import Session
    from terminal.ui import ahead
    from tools.cores import qp, stand
    from tools.dev import machine_detector

    # 1. `qp.npsum` empty-array UAF guard, `wbc_qp_solve` pre-carve `n > 128` bounds check, and multi-thread TLS.
    empty_sum = qp.npsum(np.zeros(0, dtype=np.float64))
    oversized_rejected = False
    try:
        qp.solve(np.eye(140), np.zeros(140), np.zeros((1, 140)), np.zeros(1))
    except np.linalg.LinAlgError:
        oversized_rejected = True

    def solve_one(k):
        h_mat = np.eye(4, dtype=np.float64) * 2.0
        g_vec = np.array([-1.0 * (k + 1), 0.5, -0.25, 1.0], dtype=np.float64)
        a_mat = np.eye(4, dtype=np.float64)
        b_vec = np.full(4, 0.5, dtype=np.float64)
        x, _held, _u = qp.solve(h_mat, g_vec, a_mat, b_vec)
        return x is not None and float(x[0]) <= 0.5 + 1e-9

    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        qp_tls_ok = all(pool.map(solve_one, range(16)))
    report.check('qp.npsum empty UAF guard, oversized pre-carve check, and multi-thread TLS hold',
                 empty_sum == 0.0 and oversized_rejected and qp_tls_ok,
                 (empty_sum, oversized_rejected, qp_tls_ok))

    # 2. `stand.DaqCore.begin` >10 fields stack-overflow guard and negative/NaN `world_stand_run` termination.
    daq_core = stand.DaqCore(4096)
    daq_core.begin(list(range(20)), 1, 1, 1000, 0, 0, 0, adapt=False)
    lib_s = stand.library()
    in_buf = (stand.ctypes.c_float * 16)()
    out_buf = (stand.ctypes.c_float * 3)()
    lib_s.world_stand_init(0, 1, stand.Start(0.1, 1e-4, 0.01, 1e-3, 0.0, 20000))
    lib_s.world_stand_run(0, in_buf, stand.ctypes.c_float(-1.0), out_buf)
    lib_s.world_stand_run(0, in_buf, stand.ctypes.c_float(float('nan')), out_buf)
    report.check('stand DaqCore clamps >10 fields and world_stand_run handles negative/NaN durations cleanly',
                 daq_core.state()['stride'] == 6 + 4 * 10, daq_core.state()['stride'])

    # 3. `Session.close` stops attached `lives`/`nodes`; `wire.pages` halts on non-advancing page; `HostClock.sleep` guards NaN/neg.
    closed_flags = []
    sess = Session(port='fakeboard://')
    vars(sess)['lives'] = {'m': SimpleNamespace(stop=lambda: closed_flags.append('live'))}
    vars(sess)['nodes'] = SimpleNamespace(close=lambda: closed_flags.append('nodes'))
    sess.close()
    stuck_pages = list(wire.pages(lambda _first: struct.pack('<HHH', 10, 0, 2)))
    clk = hostclock.HostClock(virtual=lambda: 1.0)
    clk.sleep(-0.5)
    clk.sleep(float('nan'))
    dummy_task = Task.__new__(Task)
    dummy_task._history = []
    recs = [Record({}, [], start_time=None, dt=0.01) for _ in range(500)]
    win = dummy_task._window(recs, deep=1.0, window=0.5)
    report.check('Session.close cleans programs, wire.pages halts on stuck cursor, and unsynced Task._window stays bounded',
                 closed_flags == ['live', 'nodes'] and len(stuck_pages) == 1 and len(dummy_task._history) <= 105 and len(win) <= 55,
                 (closed_flags, len(stuck_pages), len(dummy_task._history), len(win)))

    # 4. `ahead.is_warm` survives and cleans up a background worker that fails to import without crashing the menu.
    bad_pair = ('terminal.ui._nonexistent_audit_mod', 'render')
    kernel_s = machine_detector.work()        # a kernel in this process, as loaded now
    ahead.keep(*bad_pair)
    wait_s = bounded(FAILED_START_KERNELS * kernel_s)
    deadline = time.monotonic() + wait_s
    warm_res = False
    still_kept = True
    while time.monotonic() < deadline:
        warm_res = ahead.is_warm(bad_pair)
        with ahead.KEPT_LOCK:
            still_kept = bad_pair in ahead.KEPT
        if not still_kept:
            break
        time.sleep(0.05)
    ahead.let_go_except(None)
    report.check('ahead.is_warm catches background worker failure without raising and evicts dead worker',
                 not warm_res and not still_kept, (warm_res, still_kept, 'waited for %.0f s at the most' % wait_s))


def test_round3_audit_c11_ipc_caches_and_nan(report):
    """Verify Round-3 C11 bounds, `quick.walk` UAF/negative-start guards, `Planner` crash recovery, and NaN/knife-edge UI resilience."""
    import ctypes
    import math
    import numpy as np
    from coaxial.graphics import onboard
    from coaxial.simulated import SimulatedSession
    from machine.errors import MachineError
    from machine.rig import buses
    from machine.way import planner
    from terminal.views.quad import traces
    from tools.cores import bodied, identify, quick, way

    # 1. `quick.walk` rejects negative `start` and retains synthesized non-dict `__getitem__` leaves in `w->held` (no UAF or leak).
    import gc
    import weakref
    ext = quick.module()
    assert ext is not None
    rows = np.zeros((1, quick.WIDTH), dtype=np.int64)
    rows[0, :8] = (0, 0, 1, 0, 0, 0, 1, 2)
    words = np.zeros(1, dtype=np.uint64)
    sc = np.zeros(1, dtype=np.float64)
    own = np.zeros(1, dtype=np.uint64)
    ctx = ext.context(rows.ctypes.data, 1, ('v',), words.ctypes.data, sc.ctypes.data, own.ctypes.data,
                      words.size, sc.size, own.size)
    neg_rejected = False
    try:
        ext.walk((np.zeros(2),), ctx, -1)
    except ValueError:
        neg_rejected = True

    synth_refs = []

    class _SynthMap:
        def __getitem__(self, k):
            if k != 'v':
                raise KeyError(k)
            arr = np.array([3.0, 7.0], dtype=np.float64)
            synth_refs.append(weakref.ref(arr))
            return arr

    walk_ok = ext.walk((_SynthMap(),), ctx, 0) == 1
    kept_alive = bool(synth_refs) and synth_refs[0]() is not None
    read_vals = list((ctypes.c_double * 2).from_address(int(words[0]))) if walk_ok else []
    ext.walk((_SynthMap(),), ctx, 0)
    gc.collect()
    replaced_freed = synth_refs[0]() is None and synth_refs[1]() is not None
    del ctx
    gc.collect()
    dropped_freed = synth_refs[1]() is None
    uaf_ok = walk_ok and kept_alive and read_vals == [3.0, 7.0] and replaced_freed and dropped_freed
    report.check('quick.walk rejects negative start and retains synthesized __getitem__ leaf buffers across C call',
                 neg_rejected and uaf_ok, (neg_rejected, walk_ok, kept_alive, read_vals, replaced_freed, dropped_freed))

    # 2. `Planner` resets dead `_aside` process on child crash so subsequent `start()` respawns cleanly; `Block.close()` is idempotent.
    pl = planner.Planner()
    pl.start()
    assert pl._aside.process is not None
    pl._aside.process.kill()
    pl._aside.process.wait(timeout=bounded(KILLED_S))
    crashed_cleanly = False
    deadline = time.monotonic() + bounded(CRASH_TOLD_S)
    while time.monotonic() < deadline and pl._told_q.empty():
        time.sleep(0.02)
    pl.asked_at, pl._wait = 0.0, 0.0
    try:
        pl.answer(1.0)
    except MachineError:
        crashed_cleanly = True
    reset_after_crash = pl._aside.process is None
    pl.start()
    respawned = pl._aside.process is not None and pl._aside.process.poll() is None
    pl.close()

    blk = buses.Block(4, 2)
    blk.close()
    blk.close()
    sim = SimulatedSession()
    stopped_live = []
    vars(sim)['lives'] = {'x': type('L', (), {'stop': staticmethod(lambda: stopped_live.append(1))})()}
    sim.close()
    report.check('Planner resets and respawns after child crash, Block.close is idempotent, and SimulatedSession.close stops programs',
                 crashed_cleanly and reset_after_crash and respawned and stopped_live == [1],
                 (crashed_cleanly, reset_after_crash, respawned, stopped_live))

    # 3. `onboard.air` 90-degree knife-edge roll (`roll = pi/2`) and `traces.plot` NaN/Inf samples never raise.
    knife = onboard.air(0.1, math.pi / 2.0)
    knife_ok = bool(np.isfinite(knife).all())
    nan_trace = [(0.0, float('nan'), float('nan'), float('nan'), 25.0), (0.5, 1.2, 48.0, float('inf'), 30.0)]
    h_rows = traces.heights(nan_trace, 1.0, 48)
    b_rows = traces.buses(nan_trace, 1.0, 48)
    report.check('onboard.air knife-edge roll and traces.heights/buses with NaN/Inf render cleanly',
                 knife_ok and len(h_rows) > 0 and len(b_rows) > 0, (knife_ok, len(h_rows), len(b_rows)))

    # 4. `way.c` `wy_astar` negative/NaN cost cycle immunity and `identify.c` NaN `dt` rejection.
    lib_w = way.library()
    lib_id = identify.ensure()
    astar_ok = True
    if lib_w is not None:
        neg_cost = np.full((4, 4), -5.0, dtype=np.float64)
        neg_cost[1, 1] = float('nan')
        spent = np.empty(16, dtype=np.float64)
        came = np.empty(16, dtype=np.int32)
        hf = np.empty(64, dtype=np.float64)
        hn = np.empty(64, dtype=np.int32)
        op = np.empty(32, dtype=np.int32)
        rc_w = lib_w.wy_astar(neg_cost.ctypes.data, 4, 4, 0, 0, 3, 3,
                              spent.ctypes.data, came.ctypes.data, hf.ctypes.data, hn.ctypes.data, 64, op.ctypes.data)
        astar_ok = rc_w == 0
    id_ok = True
    if lib_id is not None:
        z = np.zeros((4, 16), dtype=np.float64)
        zi = np.zeros(4, dtype=np.int32)
        rc_id = lib_id.id_hem_anchor(
            2, 16, 0, 4, 7, 10, 12, ctypes.c_double(float('nan')), z.ctypes.data,
            0, z.ctypes.data, z.ctypes.data, zi.ctypes.data,
            0, zi.ctypes.data, z.ctypes.data, z.ctypes.data,
            z.ctypes.data, z.ctypes.data, z.ctypes.data)
        id_ok = rc_id == -1
    report.check('wy_astar terminates on negative/NaN costs and id_hem_anchor rejects NaN dt',
                 astar_ok and id_ok, (astar_ok, id_ok))
