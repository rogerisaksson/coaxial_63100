#!/usr/bin/env python3
"""A C function's arguments as ctypes declares them, against its own definition: their count.

    python -X utf8 tools/dev/arity.py          # every declaration of the tree whose count is not its C's, a line each

ctypes passes an argument past those `argtypes` names as a C variadic one. Linux's and Windows' arm64 and x86-64
pass a variadic int as they pass a named one; Apple's arm64 lays variadic arguments on the stack in slots of their
own, and the function, which names it, read another word: wbh_pass_sensed named ten and was declared nine, its
last index read as garbage, and every value the robot sensed on a Mac was laid elsewhere - it sank where it stood.
"""
import ast
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST, REPO  # noqa: E402

#: A C function's definition: its name and its parameters, up to the brace that opens its body.
DEFINED = re.compile(r'^[A-Za-z_][\w \t\*]*?\b([A-Za-z_]\w*)\s*\(([^;{)]*)\)\s*\{', re.M)
#: Where the project's own C lies, and what is not its own.
C_ROOTS, NOT_OWN = ('wbc', 'world', 'aero', 'mppi', 'se3', 'modbus', 'drive', 'filter', 'ctrl', 'daq', 'thermal',
                    'servo', 'shtp', 'boot', 'board', 'comms', 'host'), ('Drivers', 'drivers', 'build', 'node_modules',
                                                                         '.venv', '.cache')


def defined():
    """{name: [the counts of its parameters, one a definition]} over the project's own C."""
    out: dict = {}
    for root in C_ROOTS:
        for folder, folders, files in os.walk(os.path.join(REPO, root)):
            folders[:] = [f for f in folders if f not in NOT_OWN]
            for name in files:
                if not name.endswith('.c'):
                    continue
                with open(os.path.join(folder, name), encoding='utf-8', errors='replace') as f:
                    text = re.sub(r'/\*.*?\*/|//[^\n]*', ' ', f.read(), flags=re.S)
                for hit in DEFINED.finditer(text):
                    params = hit.group(2).strip()
                    count = 0 if params in ('', 'void') else params.count(',') + 1
                    out.setdefault(hit.group(1), []).append(count)
    return out


def _length(node):
    """The length of an `argtypes` expression ast `node`: a list, lists added, a list times a number; None else."""
    if isinstance(node, (ast.List, ast.Tuple)):
        return len(node.elts)
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left, right = _length(node.left), _length(node.right)
        return None if left is None or right is None else left + right
    if not isinstance(node, ast.BinOp) or not isinstance(node.op, ast.Mult):
        return None
    for seq, times in ((node.left, node.right), (node.right, node.left)):
        if isinstance(times, ast.Constant) and isinstance(times.value, int) and _length(seq) is not None:
            return _length(seq) * times.value
    return None


def declared(path, text):
    """[(path, line, the function's name, the count `argtypes` names)] of `text`'s `x.<name>.argtypes = [...]`."""
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return []
    found = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Assign):
            continue
        pairs = list(zip(node.targets[0].elts, node.value.elts)) if (
            isinstance(node.targets[0], ast.Tuple) and isinstance(node.value, ast.Tuple)) else [(node.targets[0], node.value)]
        for target, value in pairs:
            if (not isinstance(target, ast.Attribute) or target.attr != 'argtypes'
                    or not isinstance(target.value, ast.Attribute)):
                continue
            count = _length(value)
            if count is not None:
                found.append((path, node.lineno, target.value.attr, count))
    return found


def apart(items, c=None):
    """[(path, line, name, declared, its C's)] of `items` ((path, text) each) whose declared count is not the one
    its C defines - one name defined once, or every one of its definitions alike."""
    c = defined() if c is None else c
    out = []
    for path, text in items:
        if not path.endswith('.py'):
            continue
        for at, line, name, count in declared(path, text):
            counts = set(c.get(name, ()))
            if len(counts) == 1 and count not in counts:
                out.append((at, line, name, count, counts.pop()))
    return out


def staged_hits(items):
    """`apart` where the index stages a declaration or C - a declaration of every file where it stages C, whose
    definitions move under them -; none, and nothing read, where it stages neither."""
    items = list(items)
    if any(path.endswith('.c') for path, _text in items):
        return apart(every())
    return apart([(path, text) for path, text in items if path.endswith('.py') and '.argtypes' in text])


def every():
    """(path, text) of every Python file of host/ that declares a C function's arguments."""
    items = []
    for folder, folders, files in os.walk(HOST):
        folders[:] = [f for f in folders if f not in NOT_OWN]
        for name in files:
            if not name.endswith('.py'):
                continue
            path = os.path.join(folder, name)
            with open(path, encoding='utf-8') as f:
                text = f.read()
            if '.argtypes' in text:
                items.append((os.path.relpath(path, REPO).replace(os.sep, '/'), text))
    return items


def main():
    found = apart(every())
    for at, line, name, count, wanted in found:
        print('%s:%d %s declares %d arguments, its C takes %d' % (at, line, name, count, wanted))
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())
