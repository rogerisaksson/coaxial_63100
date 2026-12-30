"""The order numpy sums an einsum's terms in, read off its own result (`tools.cores.emit`'s einsums).

    perm, inner = orders.ordered(st)    # the summed letters outer to inner; an order of ORDERS
    python -X utf8 -m tools.cores.orders    # the robot's einsum forms' orders on this processor (`told`)

Each run along the innermost summed index summed in `inner` (numpy's sum_of_products), added to the
output in turn over the outer ones.
"""
import itertools
import math
from fractions import Fraction

import numpy as np

from tools.cores.trace import Ref, Untraced

#: The orders an einsum's terms may be summed in, as numpy 2's sum_of_products adds them: a plain
#: sum into its zeroed output, or SIMD lanes of 2 (SSE) or 4 (AVX2) summed across at the end; on an
#: Arm each product fused into its add (NEON's npyv_muladd a fused multiply-add: a contiguous pair
#: of operands 'lanes2fma', 'nji,nj->ni' 'seqfma'; strided ones and three plain), its unfused first.
ORDERS = ('seq', 'lanes2', 'lanes4', 'seqfma', 'lanes2fma')
#: The draws, and their seed, an einsum's order is read on where its own result fits more than one:
#: an order is numpy's algorithm, terms alike or zero leave it untold (the robot's capsules' ends, most 0
#: across, summed 'seq' where numpy's AVX2 sums in lanes).
DRAWS, SEED = 3, 5
#: The lanes of SSE and of NEON, a pair of doubles.
PAIR = 2


def same(a, b):
    """Whether `a` and `b` hold the same doubles, bit for bit."""
    a, b = np.ascontiguousarray(a, dtype=float), np.ascontiguousarray(b, dtype=float)
    return a.shape == b.shape and np.array_equal(a.view(np.int64), b.view(np.int64))


def _fma(x, y, z):
    """x * y + z rounded once, as C's fma: exact in rationals, rounded to nearest; an exact zero's sign IEEE's."""
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
        return x * y + z
    exact = Fraction(x) * Fraction(y) + Fraction(z)
    if exact == 0:
        return x * y + z
    try:
        return float(exact)
    except OverflowError:
        return math.copysign(math.inf, exact)


_FUSED = np.frompyfunc(_fma, 3, 1)


def fused(a, b, c):
    """a * b + c each rounded once (C's fma), as numpy's NEON adds a product."""
    return np.asarray(_FUSED(a, b, c), dtype=float)


def summed(A, B, order):
    """The terms A * B (..., J) summed along their last axis in `order`, numpy's arithmetic: each product
    rounded and added, or fused into its add (an order ending 'fma')."""
    J, fma = A.shape[-1], order.endswith('fma')

    def add(a, b, acc):
        return fused(a, b, acc) if fma else acc + a * b
    if order.startswith('seq'):
        acc = np.zeros(A.shape[:-1])
        for j in range(J):
            acc = add(A[..., j], B[..., j], acc)
        return acc
    v = int(order[5])
    lanes = [np.zeros(A.shape[:-1]) for _ in range(v)]
    t = 0
    while J - t >= 4 * v:
        for k in range(v):
            for u in (3, 2, 1, 0):
                lanes[k] = add(A[..., t + u * v + k], B[..., t + u * v + k], lanes[k])
        t += 4 * v
    while t < J:
        for k in range(v):
            lanes[k] = add(A[..., t + k], B[..., t + k], lanes[k]) if t + k < J else lanes[k] + 0.0
        t += v
    across = lanes[0] + lanes[1] if v == PAIR else (lanes[0] + lanes[2]) + (lanes[1] + lanes[3])
    return 0.0 + across


def fitted(A, B, want):
    """The index in ORDERS of the first order whose sum of the terms A * B along their last axis is numpy's
    `want` bit for bit (`summed`); ValueError where none is."""
    found = next((k for k, o in enumerate(ORDERS) if same(summed(A, B, o), want)), None)
    if found is None:
        raise ValueError('numpy sums its terms in none of %s here' % (ORDERS,))
    return found


def letters(st):
    """(each operand's letters, the output's, the letters summed) of an einsum statement."""
    subscripts = st.args[0].replace(' ', '')
    ins, out = subscripts.split('->')
    ops = ins.split(',')
    contracted = sorted(set(''.join(ops)) - set(out))
    if not contracted or any(len(set(o)) != len(o) for o in ops):
        raise Untraced('einsum %r: an index summed, none repeated in an operand (%s)' % (subscripts, st.where))
    return ops, out, contracted


def products(st, perm, values=None):
    """The einsum's terms (out..., the summed letters of `perm` in its order) of its operands' `values`
    (its own where None) as (A, B), broadcast alike: numpy's products left to right, the last factor B
    (1 of one operand) - a term A * B, or B's product fused into its add."""
    ops, out, _c = letters(st)
    full = out + ''.join(perm)
    factors = []
    for lets, value in zip(ops, st.args[2] if values is None else values):
        axes = [lets.index(x) for x in full if x in lets]
        moved = np.transpose(value, axes)
        factors.append(moved.reshape([value.shape[lets.index(x)] if x in lets else 1 for x in full]))
    lhs = factors[0]
    for f in factors[1:-1]:
        lhs = lhs * f
    lhs, B = np.broadcast_arrays(lhs, factors[-1] if len(factors) > 1 else np.ones(1))
    return lhs, B


def grouped(A, B, n, inner, flat=False):
    """A * B (..., n summed axes)'s terms: where `flat` (or n == 1), all n axes coalesced into
    one run summed in `inner` (as numpy's einsum coalesces contiguous trailing contracted axes);
    else each run along the last summed in `inner`, added to zero in turn over the outer ones."""
    if n == 1 or flat:
        k = math.prod(A.shape[-n:])
        return summed(A.reshape(*A.shape[:-n], k), B.reshape(*B.shape[:-n], k), inner)
    acc = np.zeros(A.shape[:-n])
    for idx in itertools.product(*[range(m) for m in A.shape[-n:-1]]):
        at = (Ellipsis,) + idx + (slice(None),)
        acc = acc + summed(A[at], B[at], inner)
    return acc


def _drawn(r, v, rng):
    """Normal draws laid as operand `v` (its Ref `r`, a constant's own array) was: numpy's loop over
    them its loop over it."""
    strides = r.strides if isinstance(r, Ref) else [s // v.itemsize for s in v.strides]
    at = Ref(None, 0, strides, v.shape).addresses()
    lo = int(at.min(initial=0))
    span = rng.normal(size=int(at.max(initial=0)) - lo + 1)
    return np.lib.stride_tricks.as_strided(span[-lo:], v.shape, [s * span.itemsize for s in strides])


def _fits(st, values, value, found):
    """The (permutation, order, flat)s of `found` whose sum of the terms of `values` is `value` bit for bit."""
    return [(perm, o, flat) for perm, o, flat in found
            if same(grouped(*products(st, perm, values), len(perm), o, flat), value)]


def _narrowed(st, found):
    """Those of `found` (`_fits`'s) that sum each of DRAWS dense draws laid as the einsum's operands as numpy does."""
    rng = np.random.default_rng(SEED)
    for _ in range(DRAWS):
        draws = [_drawn(r, v, rng) for r, v in zip(st.args[1], st.args[2])]
        found = _fits(st, draws, np.einsum(st.args[0], *draws), found)
        if not found:
            break
    return found


def fixed(st):
    """(the summed letters as they first stand, one coalesced group, 'seq'): the order of an einsum marked 'fixed'
    (`machine.blas.einsum`) on every machine - its terms, the last letter fastest, summed from zero in turn."""
    from machine import blas_twin
    letters(st)
    return (blas_twin.summed_letters(st.args[0])[2],), 'seq'


def ordered(st):
    """(the summed letters outer to inner - a coalesced inner group joined as one string -, the
    inner run's order) numpy summed an einsum's terms in, as its result and DRAWS dense draws laid
    as its operands show: unfused orders tried first and verified against dense draws so sparse or
    zero traced inputs never mask an Arm FMA kernel; fused orders tried where unfused fail. One marked
    'fixed' the robot's own (`fixed`)."""
    if st.args[3:] == ('fixed',):
        return fixed(st)
    _ops, _out, contracted = letters(st)
    perms = list(itertools.permutations(contracted))
    flats = (False, True) if len(contracted) > 1 else (False,)
    found = []
    for fma in (False, True):
        cand = [(p, o, fl) for p in perms for fl in flats for o in ORDERS if o.endswith('fma') == fma]
        found = _fits(st, None, st.value, cand)
        if found and (len(found) > 1 or not fma):
            found = _narrowed(st, found)
        if found:
            break
    if not found:
        raise Untraced('einsum %r in no order numpy sums in (%s)' % (st.args[0], st.where))
    perm, order, flat = found[0]
    if (perm, 'seq', flat) in found:
        order = 'seq'
    return ((''.join(perm),), order) if flat else (perm, order)


def told(seed=SEED):
    """[(an einsum's form, the orders of ORDERS that sum it as numpy does on this processor, bit for bit)] of
    the forms the robot's cores sum: a frame's rows into its contacts' (contiguous and strided), a sum
    over its bodies into a strided output, three operands, a transpose - what `ordered` reads off the
    robot's own statements."""
    rng = np.random.default_rng(seed)
    R, X = rng.standard_normal((16, 3, 5)), rng.standard_normal((16, 4, 5))
    Rt = np.asfortranarray(rng.standard_normal((16, 3, 5)))
    h, w = rng.standard_normal((9, 2, 3)), rng.standard_normal(9)
    a, b, c, e = (rng.standard_normal((4, 6)), rng.standard_normal((4, 6)), rng.standard_normal(6),
                  rng.standard_normal((16, 3)))
    forms = (('nij,ncj->nci', np.einsum('nij,ncj->nci', R, X), R[:, None], X[:, :, None]),
             ('nij,ncj->nci strided', np.einsum('nij,ncj->nci', Rt, X), Rt[:, None], X[:, :, None]),
             ('nia,n->ia', np.einsum('nia,n->ia', h, w), np.moveaxis(h, 0, -1), w),
             ('ij,ij,j->i', np.einsum('ij,ij,j->i', a, b, c), a * b, np.broadcast_to(c, a.shape)),
             ('nji,nj->ni', np.einsum('nji,nj->ni', R[:, :, :3], e), np.swapaxes(R[:, :, :3], 1, 2), e[:, None, :]))
    told_ = []
    for name, got, lhs, rhs in forms:
        lhs, rhs = np.broadcast_arrays(lhs, rhs)
        told_.append((name, [o for o in ORDERS if same(summed(lhs, rhs, o), got)]))
    return told_


def main():
    """Each form's orders on this processor, a line each (`told`): python -X utf8 -m tools.cores.orders."""
    from tools.dev import arithmetic
    print('numpy %s on %s' % (np.__version__, arithmetic.machine()))
    for name, fits in told():
        print('%-22s %s' % (name, ' '.join(fits) or 'none of ORDERS'))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
