"""The robot's own products and solves as an extension of this interpreter (blas_quick.c).

    q = blas_quick.module()            # the extension, or None where it cannot be built here
    q.mm(a, b), q.solve(a, b)          # wbc_fixed.h's bits: float64 arrays of one or two dimensions, any strides
    q.inv(a), q.cholesky(a), q.norm(x) # numpy's LinAlgError where numpy raises it
    q.einsum('nia,ia->n', h, p)        # whole letters, up to three float64 arrays
    q.laid(other)                      # other(name, *args): Python's way with anything else it is given

numpy's `a @ b` of two small arrays is about a microsecond, most of it the call; here a float64 array goes straight
to the C's kernel (wbc_fixed.c) at its own strides, no copy; what is neither - a stack, another type, a list, a traced
array - goes to the callable `laid` holds (`machine.blas`'s). Built once with the cores' flags for the host's
instruction sets, nothing contracted (`OPTIMISED`); where none can be built its callers keep the numpy twin.
"""
import functools
import importlib.machinery
import importlib.util
import os
import sys
import sysconfig

import numpy as np

from tools import REPO
from tools.cores import build
from tools.cores.compiler import interpreter

#: The extension's sources: its calls beside this, the kernels the robot's cores' own.
SOURCES = (os.path.join(os.path.dirname(os.path.abspath(__file__)), 'blas_quick.c'),
           os.path.join(REPO, 'wbc', 'src', 'wbc_fixed.c'))
#: The functions it has, `machine.blas`'s names.
NAMES = ('mm', 'solve', 'inv', 'cholesky', 'norm', 'einsum')


#: The cores' own optimisation (`wbc_sources.FLAGS`): no errno branch on sqrt, no floating trap read, a loop vectorised
#: where its cost model finds it pays - none changes a value.
OPTIMISED = ('-O2', '-fno-math-errno', '-fno-trapping-math', '-fvect-cost-model=dynamic')


def _laid():
    """(the extension's flags, its includes): the cores' optimisation on the host's instruction sets, nothing
    contracted (`build.native`), numpy's version in them - a build its headers'."""
    extra = (*OPTIMISED, *build.native(), '-DBLAS_QUICK_NUMPY=%s' % np.__version__, *interpreter())
    return extra, [sysconfig.get_paths()['include'], np.get_include(), os.path.join(REPO, 'wbc', 'inc'),
                   os.path.dirname(os.path.abspath(__file__))]


def current() -> bool:
    """Whether the `blas_quick` C extension is already loaded or compiled on disk for this host."""
    if module.cache_info().currsize > 0:
        return True
    extra, includes = _laid()
    return build.is_built(list(SOURCES), includes, 'blas_quick', extra)


@functools.lru_cache(maxsize=None)
def module():
    """The extension, built and loaded once a process; None where it cannot be built here."""
    try:
        extra, includes = _laid()
        path = build.cached(list(SOURCES), includes, 'blas_quick', extra)[0]
        loader = importlib.machinery.ExtensionFileLoader('_blas_quick', path)
        spec = importlib.util.spec_from_loader('_blas_quick', loader)
        if spec is None:
            raise ImportError('no spec for the built extension')
        made = importlib.util.module_from_spec(spec)
        loader.exec_module(made)
        return made
    except (RuntimeError, OSError, ImportError, AttributeError) as e:
        print('blas stays on the numpy twin: %s' % str(e)[:300], file=sys.stderr)
        return None
