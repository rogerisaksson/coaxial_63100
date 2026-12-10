"""Leak, deadlock, and C11 bounds regression tests for `test_depends.py`."""
import os
import sys
import tempfile
import time


def test_core_audit_leaks_deadlocks_and_regressor(report):
    """Regression coverage for `kept` cache leaks, `orders` 0-size reshape, `build._claimed` self-deadlock, and `warmup` pipes."""
    import gc
    import platform
    import subprocess
    import warnings
    import numpy as np
    from terminal import compiling, warmup
    from tools.cores import bodied, build, kept, orders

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
        bucket = kept._HELD.get(kept._key(p1), [])
        n_before = len(bucket)
        c2 = p2.wait(np.array([2.0, 5.0]), g2)
        n_after = len(kept._HELD.get(kept._key(p1), []))
        no_vals = all(st.value is None for st in c1.prog.statements)
        same_out = np.array_equal(p1(np.array([2.0, 5.0]), g1), p2(np.array([2.0, 5.0]), g2))
        rebound_ok = (n_before == 1 and n_after == 1 and c1.cfn is c2.cfn and no_vals and same_out)
        report.check('kept.taken rebinds equal-content array guards without duplicating _HELD or keeping st.value',
                     rebound_ok, (n_before, n_after, no_vals, same_out))
    finally:
        kept._HELD.pop(kept._key(p1), None)

    # 2. orders.grouped handles 0-size contracted arrays without ValueError.
    z_a = np.zeros((4, 0, 10, 3), dtype=np.float64)
    z_b = np.zeros((4, 0, 10, 3), dtype=np.float64)
    z_out = orders.grouped(z_a, z_b, 1, 'seq', flat=True)
    report.check('orders.grouped handles 0-size contracted arrays without reshape ValueError',
                 z_out.shape == (4, 0, 10) and z_out.size == 0, z_out.shape)

    # 3. build._claimed recovers immediately from a stale same-PID marker (no self-deadlock spin).
    with tempfile.TemporaryDirectory() as top:
        fake_lib = os.path.join(top, 'stale_probe.dll')
        marker = fake_lib + '.building'
        with open(marker, 'w', encoding='utf-8') as f:
            f.write('%d@%s' % (os.getpid(), platform.node()))
        t0 = time.monotonic()
        got_claim = build._claimed(fake_lib)
        elapsed = time.monotonic() - t0
        try:
            with build._ACTIVE_LOCK:
                in_active = marker in build._ACTIVE_MARKERS
        finally:
            build._unmarked(marker)
            with build._ACTIVE_LOCK:
                build._ACTIVE_MARKERS.discard(marker)
    report.check('build._claimed clears stale same-PID marker without self-deadlock',
                 got_claim and in_active and elapsed < 2.0, (got_claim, in_active, round(elapsed, 3)))

    # 4. warmup._close_proc and early _stop_procs close stdout pipe without ResourceWarning; compiling.stop is safe.
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always', ResourceWarning)
        proc = subprocess.Popen([sys.executable, '-X', 'utf8', '-c', 'print("0.5|TEST")'],
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        warmup._close_proc(proc)
        closed_pipe = proc.stdout is None or proc.stdout.closed
        del proc
        gc.collect()
    res_warns = [w for w in caught if issubclass(w.category, ResourceWarning)]
    compiling.stop()
    report.check('warmup._close_proc closes subprocess pipes cleanly with 0 ResourceWarnings',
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
    daq_core.begin(list(range(20)), 1, 1, 1000, 0, 0, 0, False)
    lib_s = stand.library()
    in_buf = (stand.ctypes.c_float * 16)()
    out_buf = (stand.ctypes.c_float * 3)()
    lib_s.world_stand_init(0, 1, 0.1, 1e-4, 0.01, 1e-3, 0.0, 20000)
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
    ahead.keep(*bad_pair)
    deadline = time.monotonic() + 5.0
    warm_res = False
    still_kept = True
    while time.monotonic() < deadline:
        warm_res = ahead.is_warm(bad_pair)
        with ahead._KEPT_LOCK:
            still_kept = bad_pair in ahead._KEPT
        if not still_kept:
            break
        time.sleep(0.05)
    ahead.let_go_except(None)
    report.check('ahead.is_warm catches background worker failure without raising and evicts dead worker',
                 not warm_res and not still_kept, (warm_res, still_kept))
