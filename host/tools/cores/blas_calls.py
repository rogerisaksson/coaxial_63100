"""The robot's code's products, solves and linalg calls on numpy's OpenBLAS, counted by package.

The robot's own products and solves (`machine.blas`, wbc_fixed.h) give one set of bits on every machine. numpy's -
`a @ b`, np.dot, np.matmul, np.inner, np.vdot, np.tensordot, an array's dot, np.einsum and every function of
numpy.linalg - are its OpenBLAS's, whose kernels part their last bits between machines (and on windows-11-arm
crash a solve's threads), or its einsum's, summed in its processor's lanes. Counted here file by file by its syntax
tree: an operator, a call or a reference through numpy, or a name imported from it - a norm along an axis apart,
numpy's own square root of each sum of squares, no BLAS in it. And the C's: a wbc_blas_t laid on numpy's library
(`tools.cores.motion.numpy_blas`) by the tools that lay the robot's cores.

    python -X utf8 host/tools/cores/blas_calls.py [--files] [PACKAGE ...]
"""
import argparse
import ast
import collections
import os
import sys

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

from tools.cores.libm_calls import PYTHON

#: numpy's own products and contractions by name, and its fit of a polynomial (numpy.linalg's lstsq in it).
PRODUCTS = frozenset(('dot', 'matmul', 'inner', 'vdot', 'tensordot', 'einsum', 'polyfit'))
#: numpy.linalg's names that are no call of it: its error, caught where a solve finds no answer.
NOT_CALLS = frozenset(('LinAlgError',))
#: The tools that lay the robot's cores, walked beside its Python by package (`libm_calls.PYTHON`), and the
#: simulator that lays its sessions - their scenes, their stunts, their errands - as one package more ('sim').
CORES, SIM = os.path.join(HOST, 'tools', 'cores'), os.path.join(HOST, 'tools', 'sim')
#: The names that lay numpy's library as a wbc_blas_t, and the names numpy goes by wherever it is bound - imported,
#: or handed back by a call that imports it once (`machine.eyes.stereo.numpy_once`).
BINDS, NUMPY = frozenset(('numpy_blas',)), frozenset(('np', 'numpy'))


def _plain(node, numpys, linalgs):
    """`import numpy as x` and `import numpy.linalg as y`: x a name numpy goes by, y one numpy.linalg goes by."""
    for alias in node.names:
        if alias.name == 'numpy':
            numpys.add(alias.asname or alias.name)
        elif alias.name == 'numpy.linalg' and alias.asname:
            linalgs.add(alias.asname)


def _from(node, linalgs, names):
    """`from numpy import ...` and `from numpy.linalg import ...`: linalg's name, a product's or a linalg function's."""
    for alias in node.names:
        name = alias.asname or alias.name
        if node.module == 'numpy' and alias.name == 'linalg':
            linalgs.add(name)
        elif node.module == 'numpy' and alias.name in PRODUCTS:
            names[name] = 'np.' + alias.name
        elif node.module == 'numpy.linalg' and alias.name not in NOT_CALLS:
            names[name] = 'linalg.' + alias.name


def _imported(tree):
    """(the names a source's numpy goes by, its numpy.linalg's, {a name: the call it was imported as})."""
    numpys: set[str] = set(NUMPY)
    linalgs: set[str] = set()
    names: dict[str, str] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            _plain(node, numpys, linalgs)
        elif isinstance(node, ast.ImportFrom) and node.module in ('numpy', 'numpy.linalg'):
            _from(node, linalgs, names)
    return numpys, linalgs, names


def _linalg(of, numpys, linalgs):
    """Whether the expression `of` is numpy.linalg by those names: `np.linalg` or a name it was imported as."""
    if isinstance(of, ast.Name):
        return of.id in linalgs
    return (isinstance(of, ast.Attribute) and of.attr == 'linalg' and isinstance(of.value, ast.Name)
            and of.value.id in numpys)


def _attribute(node, numpys, linalgs):
    """'np.einsum' or 'linalg.solve' of an attribute through numpy or its linalg, None of another."""
    if isinstance(node.value, ast.Name) and node.value.id in numpys and node.attr in PRODUCTS:
        return 'np.' + node.attr
    if node.attr not in NOT_CALLS and _linalg(node.value, numpys, linalgs):
        return 'linalg.' + node.attr
    return None


def _numpys(node, numpys, linalgs, names):
    """The numpy product or linalg call the expression `node` is of those names (`_imported`), None of none."""
    if isinstance(node, (ast.BinOp, ast.AugAssign)) and isinstance(node.op, ast.MatMult):
        return '@'
    if isinstance(node, ast.Attribute):
        return _attribute(node, numpys, linalgs)
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == 'dot':
        of = node.func.value
        return None if isinstance(of, ast.Name) and (of.id in numpys or of.id == 'blas') else '.dot'
    if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load):
        return names.get(node.id)
    return None


def _along(tree):
    """The norms taken along an axis - `axis` a keyword or a third argument -, their called expressions: numpy's own
    square root of each sum of squares, no BLAS in it."""
    return {id(node.func) for node in ast.walk(tree) if isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute) and node.func.attr == 'norm'
            and (len(node.args) > 2 or any(k.arg == 'axis' for k in node.keywords))}


def python(source):
    """Counter of a Python source's numpy products and linalg calls: '@', 'np.einsum', 'linalg.solve', '.dot'."""
    tree = ast.parse(source)
    by, along = _imported(tree), _along(tree)
    return collections.Counter(filter(None, (_numpys(node, *by) for node in ast.walk(tree) if id(node) not in along)))


def bindings(source):
    """Counter of a source's calls that lay numpy's library as a wbc_blas_t: 'numpy_blas'."""
    tree = ast.parse(source)
    return collections.Counter(
        name for node in ast.walk(tree) if isinstance(node, ast.Call)
        for name in [node.func.id if isinstance(node.func, ast.Name) else
                     node.func.attr if isinstance(node.func, ast.Attribute) else None] if name in BINDS)


def counted():
    """{package or 'cores': {file: Counter}}: every numpy product, linalg call and binding of numpy's library the
    robot's code makes, where it stands."""
    out = collections.defaultdict(dict)
    for folder, _, files in os.walk(PYTHON):
        for name in sorted(files):
            if not name.endswith('.py'):
                continue
            path = os.path.join(folder, name)
            rel = os.path.relpath(path, PYTHON).replace(os.sep, '/')
            with open(path, encoding='utf-8') as f:
                found = python(f.read())
            if found:
                out[rel.split('/')[0] if '/' in rel else rel][rel] = found
    for folder, _, files in os.walk(SIM):
        for name in sorted(files):
            if not name.endswith('.py'):
                continue
            with open(os.path.join(folder, name), encoding='utf-8') as f:
                found = python(f.read())
            if found:
                out['sim'][os.path.relpath(os.path.join(folder, name), SIM).replace(os.sep, '/')] = found
    for name in sorted(os.listdir(CORES)):
        if not name.endswith('.py'):
            continue
        with open(os.path.join(CORES, name), encoding='utf-8') as f:
            found = bindings(f.read())
        if found:
            out['cores'][name] = found
    return dict(out)


def totals(found=None):
    """{package or 'cores': its count} over `counted`."""
    return {where: sum(sum(n.values()) for n in files.values()) for where, files in (found or counted()).items()}


def main():
    ap = argparse.ArgumentParser(description="The robot's code's numpy products, solves and linalg calls, by package.")
    ap.add_argument('only', nargs='*', help="packages, or 'cores' (default: all)")
    ap.add_argument('--files', action='store_true', help='file by file, each call by its name')
    args = ap.parse_args()
    found = counted()
    for where in sorted(found):
        if args.only and where not in args.only:
            continue
        names = collections.Counter()
        for n in found[where].values():
            names.update(n)
        print('%-12s %4d  %s' % (where, sum(names.values()), ' '.join('%s %d' % kv for kv in names.most_common(8))))
        for rel, n in sorted(found[where].items()) if args.files else ():
            print('    %-34s %3d  %s' % (rel, sum(n.values()), ' '.join('%s %d' % kv for kv in n.most_common())))
    print('%-12s %4d' % ('all', sum(totals(found).values())))


if __name__ == '__main__':
    main()
