"""The robot's own products and solves (wbc_fixed.h) for test_platform: C beside its twin.

Seeded operands exact on every machine (`machine.sown.uniform`); each product and solve through the interpreter's
extension (`tools.cores.blas_quick`), the cores' library (wbc_blas.c's own path, `wbh_matmul_view`) and a part the
tracer compiles (`tools.cores.bodied`) against the numpy twin (`machine.blas_twin`) bit for bit, at every layout a
view takes - C's and Fortran's order, a stride, a reversed axis, a broadcast row, a vector either side - and every
size a tile, a column, a panel's carry past KC terms; a pivot of zero and one not positive raise as numpy's do."""
import ctypes

import numpy as np

from machine import blas, blas_twin, sown

#: (rows, terms, columns) of the products: a scalar's, the column path's, the tiles', a panel's carry past KC (256).
SHAPES = ((1, 1, 1), (1, 3, 1), (3, 3, 3), (2, 3, 3), (3, 3, 1), (6, 6, 6), (4, 8, 8), (5, 9, 17), (18, 18, 18),
          (9, 18, 9), (39, 39, 39), (39, 39, 13), (21, 39, 21), (64, 2, 16), (3, 300, 9), (8, 600, 16), (0, 3, 2),
          (3, 0, 2))
#: The solves' sizes.
SIZES = (1, 2, 3, 6, 9, 18, 39, 64)


def _same(a, b):
    a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
    return a.shape == b.shape and np.array_equal(np.ascontiguousarray(a).view(np.int64), np.ascontiguousarray(b).view(np.int64))


def _layouts(a, b):
    """(name, a, b) of the same values at the layouts a view takes."""
    wide_a, wide_b = np.zeros((a.shape[0], 2 * a.shape[1])), np.zeros((b.shape[0], 2 * b.shape[1]))
    wide_a[:, ::2], wide_b[:, ::2] = a, b
    return (('C', a, b), ('F', np.asfortranarray(a), np.asfortranarray(b)), ('strided', wide_a[:, ::2], wide_b[:, ::2]),
            ('transposed', np.ascontiguousarray(a.T).T, np.ascontiguousarray(b.T).T),
            ('reversed', np.ascontiguousarray(a[::-1])[::-1], np.ascontiguousarray(b[:, ::-1])[:, ::-1]))


def products(report, rng):
    """Every shape at every layout and each vector case: the extension, the library and the twin alike; their
    outputs, for the digest."""
    from tools.cores import blas_quick, motion, wbc as core
    q = blas_quick.module()
    lib = core.library()
    fn = lib.wbh_matmul_view
    fn.argtypes = [ctypes.c_void_p, ctypes.c_int64, ctypes.c_int64, ctypes.c_void_p, ctypes.c_int64, ctypes.c_int64,
                   ctypes.c_void_p, ctypes.c_int64, ctypes.c_int64, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                   ctypes.c_void_p]
    fn.restype = None
    own = motion.own_blas()
    out, apart, told = [], [], 0
    for m, n, p in SHAPES:
        a, b = sown.uniform(rng, -1.0, 1.0, (m, n)), sown.uniform(rng, -1.0, 1.0, (n, p))
        for name, xa, xb in _layouts(a, b):
            twin = blas_twin.mm(xa, xb)
            got = np.zeros((m, p))
            fn(xa.ctypes.data, xa.strides[0] // 8, xa.strides[1] // 8, xb.ctypes.data, xb.strides[0] // 8,
               xb.strides[1] // 8, got.ctypes.data, p, 1, m, n, p, ctypes.addressof(own))
            told += 1
            if not (_same(q.mm(xa, xb), twin) if q is not None else True) or not _same(got, twin):
                apart.append('%s %s' % ((m, n, p), name))
            out.append(twin)
        lines = (('row', a[0], b), ('column', a, b[:, 0]), ('dot', a[0], b[:, 0])) if m and p and n else ()
        for name, xa, xb in lines:
            told += 1
            if not _same(blas.mm(xa, xb), blas_twin.mm(xa, xb)):
                apart.append('%s %s' % ((m, n, p), name))
            out.append(blas.mm(xa, xb))
    report.check("the robot's products: its extension, its cores' library and its twin alike at %d layouts" % told,
                 not apart, ', '.join(apart[:6]) or '%d bit for bit' % told)
    return out


def solves(report, rng):
    """Each size's solve of a vector and of five, its inverse and a Cholesky: the extension and the twin alike, within
    numpy's own of the exact answer; a pivot of zero and one not positive numpy's LinAlgError. Their outputs."""
    out, apart, worst = [], [], 0.0
    for n in SIZES:
        a = sown.uniform(rng, -1.0, 1.0, (n, n)) + n * np.eye(n)
        u = sown.uniform(rng, -1.0, 1.0, n)
        s = u[:, None] * u[None, :] + np.diag(sown.uniform(rng, 1.0, 2.0, n))
        v, k = sown.uniform(rng, -1.0, 1.0, n), sown.uniform(rng, -1.0, 1.0, (n, 5))
        for name, got, twin, numpy_ in (('solve', blas.solve(a, v), blas_twin.solve(a, v), np.linalg.solve(a, v)),
                                        ('solves', blas.solve(a, k), blas_twin.solve(a, k), np.linalg.solve(a, k)),
                                        ('inv', blas.inv(a), blas_twin.inv(a), np.linalg.inv(a)),
                                        ('cholesky', blas.cholesky(s), blas_twin.cholesky(s), np.linalg.cholesky(s))):
            if not _same(got, twin):
                apart.append('%s %d' % (name, n))
            worst = max(worst, float(np.abs(got - numpy_).max(initial=0.0)))
            out.append(got)
    raised = []
    for name, call in (('solve', lambda: blas.solve(np.zeros((3, 3)), np.ones(3))), ('inv', lambda: blas.inv(np.zeros((2, 2)))),
                       ('cholesky', lambda: blas.cholesky(-np.eye(2)))):
        try:
            call()
        except np.linalg.LinAlgError:
            raised.append(name)
    report.check("the robot's solves: its extension and its twin alike, numpy's within %.1e" % worst,
                 not apart and worst < 1e-12, ', '.join(apart[:6]) or '%d sizes bit for bit' % len(SIZES))
    report.check("a pivot of zero and one not positive raise numpy's LinAlgError", raised == ['solve', 'inv', 'cholesky'],
                 raised)
    return out


#: The einsums the robot's code sums (`machine.blas.einsum`), each its operands' shapes: two and three operands, a
#: transpose's, a summed pair, none of a size.
FORMS = (('nia,ia->n', (13, 2, 3), (2, 3)), ('nia,n->ia', (13, 2, 3), (13,)), ('ij,ij->i', (9, 2), (9, 2)),
         ('nij,nj->ni', (18, 3, 3), (18, 3)), ('kji,kj->ki', (7, 3, 3), (7, 3)), ('kji,j->ki', (7, 3, 3), (3,)),
         ('kjab,kjb->kja', (2, 2, 3, 3), (2, 2, 3)), ('nij,ncj->nci', (5, 3, 4), (5, 6, 4)),
         ('ij,ij,j->i', (4, 6), (4, 6), (6,)), ('kji,kj->ki', (0, 3, 3), (0, 3)))


def contractions(report, rng):
    """Each einsum form and each norm through the extension and the twin alike, at C's order and at a strided view of
    the same values; their outputs."""
    out, apart = [], []
    for spec, *shapes in FORMS:
        ops = [sown.uniform(rng, -1.0, 1.0, shape) for shape in shapes]
        wide = [np.repeat(x, 2, axis=-1)[..., ::2] if x.ndim else x for x in ops]
        twin = blas_twin.einsum(spec, *ops)
        if not (_same(blas.einsum(spec, *ops), twin) and _same(blas.einsum(spec, *wide), twin)):
            apart.append(spec)
        out.append(twin)
    for shape in ((5,), (3, 4), (0,)):
        x = sown.uniform(rng, -1.0, 1.0, shape)
        if not (_same(blas.norm(x), blas_twin.norm(x)) and _same(blas.norm(np.asfortranarray(x)), blas_twin.norm(x))):
            apart.append('norm %s' % (shape,))
        out.append(np.atleast_1d(blas.norm(x)))
    report.check("the robot's einsums and norms: its extension and its twin alike at %d forms" % len(FORMS),
                 not apart, ', '.join(apart[:6]) or '%d forms bit for bit' % len(FORMS))
    return out


def traced(report, rng):
    """A part the tracer compiles of the robot's own calls (products of a vector and of matrices, a transpose, a solve,
    an inverse, two einsums, a norm and a dot) held bit for bit, its C the robot's own kernels; its outputs."""
    from tools.cores import bodied

    def fn(a, x, h, s, e, p):
        y = blas.mm(a, x) + blas.mm(a.T, x)
        k = blas.mm(blas.mm(h, s), h.T)
        z = blas.einsum('nia,ia->n', e, p)
        return (y, k, blas.solve(s[:3, :3] + 3.0 * np.eye(3), x[:3]), blas.inv(k + 9.0 * np.eye(len(k))), z,
                blas.einsum('nia,n->ia', e, z), blas.norm(x), blas.dot(x, y))
    shapes = ((6, 6), (6,), (4, 6), (6, 6), (13, 2, 3), (2, 3))
    args = [sown.uniform(rng, -1.0, 1.0, shape) for shape in shapes]
    part = bodied.on_args(fn, 'platform_blas', tuple(range(len(args))))
    part.wait(*args)
    fresh = [sown.uniform(rng, -1.0, 1.0, shape) for shape in shapes]
    alike = all(_same(g, w) for at in (args, fresh) for g, w in zip(part(*at), fn(*at)))
    report.check("a part of the robot's own calls compiled and held, its C its python's bit for bit",
                 part.c is not None and alike, 'held %s, why %s' % (part.c is not None, part.why))
    return [np.asarray(x, dtype=np.float64) for x in part(*fresh)]
