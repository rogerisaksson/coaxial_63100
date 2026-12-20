"""The stack's dual active set in C beside `machine.stack.qp.solve` on random QPs (tools.cores.qp).

Unknowns 2 to 60 under 0 to 200 rows met at a point drawn: rows too short to keep, problems no x meets, warm starts
from the last solve's held rows, the dual given one step so the interior point answers - the C's x, the rows it
holds and their multipliers are the python's bit for bit on an exact host, within their last bits elsewhere; a
solve's time. The dual's QR (wbc_qr) beside `qp.householder` on every shape it takes, bit for bit; a QR's time."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report
from machine import sown

#: Problems drawn, and how far the C may sit from the python where numpy dispatches elsewhere.
DRAWS, APART = 120, 1e-9


def _drawn(rng, n, m, meets=True):
    """(H, g, A, b) of n unknowns under m rows: H positive definite, a tenth of the rows too short to keep, every
    row met at a point drawn (some by a hair) - or two rows no x meets, the first against the second."""
    import numpy as np
    B = rng.normal(size=(n, n))
    H = B.T @ B + 0.1 * np.eye(n)
    A = rng.normal(size=(m, n))
    A[rng.random(m) < 0.1] = 0.0
    b = A @ rng.normal(size=n) + sown.uniform(rng, 0.0, 1.0, size=m) ** 2
    if not meets and m > 1:
        A[0], b[0], b[1] = -A[1], -1.0, -1.0
    return H, rng.normal(size=n), A, b


def _apart(ours, theirs):
    """How far two solves sit apart: nan where one meets its rows and the other does not or the rows held differ, else
    the most any x or multiplier differs."""
    import numpy as np
    if (ours[0] is None) != (theirs[0] is None) or tuple(ours[1]) != tuple(theirs[1]):
        return float('nan')
    if ours[0] is None:
        return 0.0
    return max(float(np.abs(ours[0] - theirs[0]).max()), float(np.abs(ours[2] - theirs[2]).max()) if len(ours[2]) else 0.0)


def test_the_dual_active_set_in_c_is_the_stacks(report):
    """`wbc_qp_solve` beside `qp.solve` over DRAWS random problems, cold, warm from the rows held and with the dual
    given one step (`most`) so the interior point answers."""
    import numpy as np
    from machine.stack import qp
    from tools.cores import motion as c_motion, qp as c_qp
    rng = np.random.default_rng(3)
    worst, unlike, none, warmed, interior = 0.0, 0, 0, 0, 0
    for k in range(DRAWS):
        n, m = int(rng.integers(2, 61)), int(rng.integers(0, 201)) if k % 7 else 0
        H, g, A, b = _drawn(rng, n, m, k % 7 != 3)
        ours = qp.solve(H, g, A, b)
        apart = _apart(ours, c_qp.solve(H, g, A, b))
        none += ours[0] is None
        if ours[0] is not None and m:
            g2 = g + 0.01 * rng.normal(size=n)
            apart = max(apart, _apart(qp.solve(H, g2, A, b, ours[1]), c_qp.solve(H, g2, A, b, ours[1])))
            warmed += 1
        if k % 5 == 0 and m:
            apart = max(apart, _apart(qp.solve(H, g, A, b, most=1), c_qp.solve(H, g, A, b, most=1)))
            interior += 1
        unlike += int(apart != apart or apart > APART)
        worst = max(worst, apart) if apart == apart else worst
    line = '%d problems (%d none meets, %d warm, %d by the interior point): %d unlike, %.1e apart at most' % (
        DRAWS, none, warmed, interior, unlike, worst)
    if c_motion.exact_host():
        report.check("the dual active set in C is the stack's bit for bit, cold, warm and where the interior point answers",
                     unlike == 0 and worst == 0.0 and none > 0 and interior > 0, line)
    else:
        report.check("the dual active set in C is the stack's within its last bits where numpy dispatches elsewhere",
                     unlike == 0 and none > 0 and interior > 0, line)
    H, g, A, b = _drawn(rng, 40, 120)
    t = time.perf_counter()
    for _ in range(20):
        c_qp.solve(H, g, A, b)
    us = 1e6 * (time.perf_counter() - t) / 20
    report.check('a solve of 40 unknowns under 120 rows on this host', us < 20000.0, '%.0f us' % us)


def test_the_qr_in_c_is_its_numpy_twins(report):
    """`wbc_qr` beside `qp.householder` on every shape of 1 to 48 rows and on 129 to 136 (its reflectors' sums past
    one of npsum's blocks): random columns, a zero column, a column repeated - Q and R bit for bit; a QR's time."""
    import numpy as np
    from machine.stack import qp
    from tools.cores import motion as c_motion, qp as c_qp
    rng = np.random.default_rng(5)
    shapes = [(m, q) for m in range(1, 49) for q in range(1, m + 1)] + [(m, q) for m in range(129, 137) for q in (1, 9, 17)]
    worst, unlike = 0.0, 0
    for k, (m, q) in enumerate(shapes):
        a = rng.normal(size=(m, q))
        if q > 2 and k % 3 == 1:
            a[:, 1] = 0.0
        if q > 3 and k % 3 == 2:
            a[:, 3] = a[:, 0]
        theirs = c_qp.qr(a)
        pairs = list(zip(qp.householder(a), theirs)) if theirs is not None else []
        same = bool(pairs) and all(x.shape == y.shape and x.tobytes() == y.tobytes() for x, y in pairs)
        worst = max([worst] + [float(np.abs(x - y).max()) for x, y in pairs if x.shape == y.shape])
        unlike += not same
    line = '%d shapes: %d unlike, %.1e apart at most' % (len(shapes), unlike, worst)
    if c_motion.exact_host():
        report.check("the QR in C is its numpy twin's bit for bit", unlike == 0, line)
    else:
        report.check("the QR in C is its numpy twin's within its last bits where numpy dispatches elsewhere",
                     worst <= APART, line)
    a = rng.normal(size=(39, 20))
    t = time.perf_counter()
    for _ in range(200):
        c_qp.qr(a)
    us = 1e6 * (time.perf_counter() - t) / 200
    report.check('a QR of 39 rows by 20 on this host', us < 2000.0, '%.1f us' % us)


def test_wbc_matmul_copies_strided_views_as_numpy(report):
    """`wbc_matmul` copies non-blasable 2-d operands and outputs as numpy 2.5 does, matching
    `np.matmul` bit for bit across strided, negative-stride, broadcast, syrk, and heap-sized views."""
    import ctypes
    import numpy as np
    from tools.cores import motion, wbc as core
    lib = core.library()
    fn = lib.wbh_matmul_view
    fn.argtypes = [ctypes.c_void_p, ctypes.c_int64, ctypes.c_int64,
                   ctypes.c_void_p, ctypes.c_int64, ctypes.c_int64,
                   ctypes.c_void_p, ctypes.c_int64, ctypes.c_int64,
                   ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_void_p]
    fn.restype = None
    blas = motion.numpy_blas()
    rng = np.random.default_rng(7)
    A, B = rng.normal(size=(24, 24)), rng.normal(size=(24, 24))
    Ac = np.ascontiguousarray(A[::2, ::2])
    BigA, BigB = rng.normal(size=(140, 140)), rng.normal(size=(140, 140))
    row = rng.normal(size=(1, 16))
    cases = [
        ('both strided', A[::2, ::2], B[::2, ::2], np.zeros((12, 12))),
        ('col and row strided', A[:, ::2], B[::2, :], np.zeros((24, 24))),
        ('left strided', A[::2, ::2], B[:12, :12], np.zeros((12, 12))),
        ('right strided', A[:12, :12], B[::2, ::2], np.zeros((12, 12))),
        ('negative outer stride', A[::-1, :], B, np.zeros((24, 24))),
        ('negative inner stride', A[:, ::-1], B[::-1, :], np.zeros((24, 24))),
        ('broadcast zero stride', np.broadcast_to(row, (12, 16)), B[:16, :10], np.zeros((12, 10))),
        ('strided A @ A.T', A[:10:2, :16:2], A[:10:2, :16:2].T, np.zeros((5, 5))),
        ('contig A @ A.T strided out', Ac[:5, :8], Ac[:5, :8].T, np.zeros((10, 10))[::2, ::2]),
        ('strided a, b, and out', A[::2, ::2], B[::2, ::2], np.zeros((24, 24))[::2, ::2]),
        ('strided a, b into F out', A[::2, ::2], B[::2, ::2], np.asfortranarray(np.zeros((12, 12)))),
        ('heap copy 70x70 strided', BigA[::2, ::2], BigB[::2, ::2], np.zeros((70, 70))),
    ]
    bad = []
    for name, xa, xb, out in cases:
        want, got = np.zeros_like(out), np.zeros_like(out)
        np.matmul(xa, xb, out=want)
        fn(xa.ctypes.data, xa.strides[0] // 8, xa.strides[1] // 8,
           xb.ctypes.data, xb.strides[0] // 8, xb.strides[1] // 8,
           got.ctypes.data, got.strides[0] // 8, got.strides[1] // 8,
           xa.shape[0], xa.shape[1], xb.shape[1], ctypes.addressof(blas))
        if not np.array_equal(got, want):
            bad.append('%s (max %.1e)' % (name, float(np.abs(got - want).max())))
    v = rng.normal(size=(12,))
    want_v, got_v = np.zeros(12)[::-1], np.zeros(12)[::-1]
    np.matmul(Ac, v, out=want_v)
    fn(Ac.ctypes.data, Ac.strides[0] // 8, Ac.strides[1] // 8,
       v.ctypes.data, v.strides[0] // 8, 0,
       got_v.ctypes.data, got_v.strides[0] // 8, 0,
       12, 12, 1, ctypes.addressof(blas))
    if not np.array_equal(got_v, want_v):
        bad.append('gemv reversed out (max %.1e)' % float(np.abs(got_v - want_v).max()))
    report.check('wbc_matmul matches numpy 2.5 bit for bit on strided views', not bad,
                 '; '.join(bad[:4]) or '%d view shapes bit for bit' % (len(cases) + 1))


ROSTER = (test_the_dual_active_set_in_c_is_the_stacks, test_the_qr_in_c_is_its_numpy_twins,
          test_wbc_matmul_copies_strided_views_as_numpy)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
