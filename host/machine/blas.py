"""The robot's own products and solves as its code calls them: one set of bits, numpy's names.

    from machine import blas
    c = blas.mm(a, b)                      # a @ b: numpy's matmul of vectors and matrices, a stack of them too
    s = blas.dot(x, y)                     # x @ y of two vectors, a float
    r = blas.norm(x)                       # np.linalg.norm(x) of no axis: sqrt of its dot with itself
    x = blas.solve(a, b), blas.inv(a), blas.cholesky(a)   # np.linalg's, LinAlgError where numpy raises it
    z = blas.einsum('nia,ia->n', h, p)     # np.einsum of whole letters
    x, rank, z = blas.lstsq(a, b)          # the least-norm least squares, a's rank and null space (blas_twin's)
    z = blas.null(a, rcond, floor)         # a's null space alone
    p, (w, v) = blas.pinv(a), blas.eigh(s) # np.linalg's pinv, eigh: numpy's elementwise operations alone

numpy's own products and solves are its OpenBLAS's, whose kernels part their last bits between machines - Windows'
build and Linux's on one processor, x86-64's and arm64's -, and its einsum sums in its processor's lanes, fused on an
Arm: what the robot computes with them parts between machines. These are wbc_fixed.h's bits: each sum from zero, its
terms in their index's order, each product rounded then added; a solve LU with partial pivoting, a Cholesky
unblocked. Each name is an extension of this interpreter's call (`tools.cores.blas_quick`): a float64 array of one or
two dimensions straight to the C's kernels; anything else - a stack, another type, a list - laid as numpy's float64
and handed to the numpy twin (`machine.blas_twin`: the same bits, numpy's elementwise operations alone), as every call
where no compiler builds the extension; an array the robot's tracer follows (`tools.cores.trace`'s) its own
statement, the C's kernel in the part it is compiled into.
"""
import functools
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas_twin
from tools.cores import blas_quick

#: numpy's own error where a solve finds no answer: the one the robot's code catches.
LinAlgError = np.linalg.LinAlgError
_QUICK = blas_quick.module()


def _other(name, *args):
    """`name` of what C does not take as it is: an array the tracer follows its own statement (its `fixed`); else the
    numpy twin's, numpy's arrays as float64 - an einsum's spec as it is."""
    for a in args:
        fixed = getattr(a, 'fixed', None)
        if fixed is not None:
            return fixed(name, *args)
    held = blas_quick.ARRAYS.get(name)
    lead = args[:1] if name == 'einsum' else ()
    rest, after = (args[len(lead):], ()) if held is None else (args[:held], args[held:])
    if any(np.iscomplexobj(a) for a in rest):
        raise TypeError('blas.%s of a complex number: the kernels take reals alone' % name)
    return getattr(blas_twin, name)(*lead, *[np.asarray(a, dtype=np.float64) for a in rest], *after)


if _QUICK is not None:
    _QUICK.laid(_other)
#: Each name's way, laid once: the extension's call, or the twin's through `_other` where none is built.
(mm, solve, inv, cholesky, norm, einsum) = (getattr(_QUICK, name) if _QUICK is not None else functools.partial(_other, name)
                                            for name in blas_quick.NAMES)
#: x @ y of two vectors, a float: the product's own call.
dot = mm
#: The least squares and eigensystems (wbc_solved.h): a pivoted QR, a null space, least squares, a pseudo-inverse, a
#: symmetric eigensystem - positional, the extension's calls or the twin's.
(qrp, null, lstsq, pinv, eigh) = (getattr(_QUICK, name) if _QUICK is not None else functools.partial(_other, name)
                                  for name in blas_quick.SOLVED)
