#!/usr/bin/env python3
"""Audit control-law and firmware functions for unjustified inline magic numeric literals."""
import argparse
import ast
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import token_budget

REPO = token_budget.REPO

#: Python control-law, estimation, solver, vision, actuation, and simulated-hardware roots.
PY_ROOTS = (
    'host/machine/aerobat',
    'host/machine/aircraft',
    'host/machine/eyes',
    'host/machine/helicopter',
    'host/machine/identify',
    'host/machine/law',
    'host/machine/moves',
    'host/machine/ornithopter',
    'host/machine/process',
    'host/machine/senses',
    'host/machine/solver',
    'host/machine/stack',
    'host/machine/way',
    'host/coaxial/control',
    'host/coaxial/devices',
    'host/coaxial/kalman',
    'host/coaxial/model',
    'host/coaxial/simulated',
)

#: C11 real-time core, firmware board, and plant-model roots scanned inside function bodies.
C_ROOTS = (
    'aero/src',
    'board/src',
    'ctrl/src',
    'drive/src',
    'filter/src',
    'mppi/src',
    'se3/src',
    'thermal/src',
    'wbc/src',
    'world/src',
)

#: Declarative hardware tables, OS affinity specs, and peer-worktree modules in active flight.
EXEMPT_PY = frozenset({
    'host/machine/aircraft/senses.py',
    'host/machine/law/latent.py',
    'host/machine/law/stride.py',
    'host/machine/process/placed.py',
})

#: C11 files implementing pure polynomial/Rodrigues approximations or CBLAS enums.
EXEMPT_C = frozenset({
    'aero/src/aero_turn.c',
    'drive/src/drive_math.c',
    'wbc/src/wbc_blas.c',
    'wbc/src/wbc_libm.c',
})

#: Small structural counts, unit conversions, and standard mathematical fractions/angles.
TRIVIAL_INTS = frozenset({
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 16, 24, 32, 36,
    60, 64, 90, 100, 128, 169, 180, 255, 256, 360, 1000, 1024, 3600,
})
TRIVIAL_FLOATS = frozenset({
    0.0, 0.0625, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0,
    6.0, 8.0, 10.0, 12.0, 24.0, 60.0, 90.0, 100.0, 180.0, 360.0, 3600.0,
    1e-300, 1e300,
})

#: Python that states no law: a package's own page, a table a tool writes.
UNREAD = ('__init__.py', '_rows.py')

_C_NUM_RE = re.compile(
    r'(?<![A-Za-z0-9_])(0[xX][0-9a-fA-F]+|\d+\.\d*(?:[eE][-+]?\d+)?|\d+[eE][-+]?\d+|\d+)[uUlLfF]*\b'
)


def _is_pow10(v):
    if v <= 0.0:
        return False
    lg = math.log10(v)
    return abs(lg - round(lg)) < 1e-9 and -15 <= round(lg) <= 15


def _is_pow2_or_mask(n):
    if n <= 0:
        return False
    return (n & (n - 1)) == 0 or ((n + 1) & n) == 0


def _is_trivial_num(v):
    av = abs(v)
    if isinstance(v, int) and not isinstance(v, bool):
        return av in TRIVIAL_INTS or _is_pow2_or_mask(av) or _is_pow10(float(av))
    if isinstance(v, float):
        if av in TRIVIAL_FLOATS or _is_pow10(av):
            return True
        if math.isfinite(av) and av == int(av) and _is_pow2_or_mask(int(av)):
            return True
        return False
    return True


def _is_math_context(line, v):
    """Exempt established textbook formulas: 20*log10 / 10^(dB/20), sqrt(5), 2e-3 central diff, xorshift32."""
    av = abs(v)
    if av == 20.0 and ('log10' in line or 'LN10' in line or 'power(10.0' in line or 'exp' in line):
        return True
    if av == 5.0 and 'sqrt(5.0)' in line:
        return True
    if av == 2e-3 and '1e-3' in line:
        return True
    if av == 2e-9 and '1e-9' in line:
        return True
    if av == 17 and '^=' in line and '>>' in line:
        return True
    if av in (11, 12, 25, 27) and ('^=' in line or '0x2545F4914F6CDD1D' in line):
        return True
    return False


def _strip_c(text):
    """Strip C comments and string/char literals while preserving line numbers."""
    out, i, n = [], 0, len(text)
    while i < n:
        c = text[i]
        if c == '/' and i + 1 < n and text[i + 1] == '/':
            while i < n and text[i] != '\n':
                i += 1
        elif c == '/' and i + 1 < n and text[i + 1] == '*':
            i += 2
            while i + 1 < n and not (text[i] == '*' and text[i + 1] == '/'):
                if text[i] == '\n':
                    out.append('\n')
                i += 1
            i += 2
        elif c in ('"', "'"):
            q = c
            out.append(c)
            i += 1
            while i < n and text[i] != q:
                if text[i] == '\\' and i + 1 < n:
                    i += 2
                else:
                    if text[i] == '\n':
                        out.append('\n')
                    i += 1
            out.append(q)
            i += 1
        else:
            out.append(c)
            i += 1
    return ''.join(out)


def _text(rel):
    with open(os.path.join(REPO, *rel.split('/')), encoding='utf-8') as f:
        return f.read()


def held(rel):
    """Whether `rel` is under a root held at no breach at all: PY_ROOTS' Python, C_ROOTS' C, none of those exempt."""
    if rel.endswith('.py'):
        return rel.startswith(tuple(root + '/' for root in PY_ROOTS)) and rel not in EXEMPT_PY and not rel.endswith(UNREAD)
    return rel.lower().startswith(tuple(root + '/' for root in C_ROOTS)) and rel.lower() not in EXEMPT_C


def trivial(v):
    """Whether the number `v` needs no name: a count, a unit's factor, a power."""
    return _is_trivial_num(v)


def scan_py(rel, text):
    """[(rel, line, scope, value)] of the unnamed numbers in the functions of `rel`'s Python `text`."""
    lines = text.splitlines()
    if lines and token_budget.GENERATED in lines[0]:
        return []
    tree = ast.parse(text, rel)
    parents = {}
    for parent in ast.walk(tree):
        for child in ast.iter_child_nodes(parent):
            parents[child] = parent

    def in_subscript(node):
        cur = node
        while cur in parents:
            p = parents[cur]
            if isinstance(p, ast.Subscript) and cur is p.slice:
                return True
            if isinstance(p, (ast.Slice, ast.Tuple, ast.UnaryOp)):
                cur = p
                continue
            break
        return False

    hits = []

    def visit_fn(fn_node, fn_name):
        for child in ast.walk(fn_node):
            if isinstance(child, ast.Constant) and type(child.value) in (int, float):
                val = child.value
                if _is_trivial_num(val):
                    continue
                if isinstance(val, int) and in_subscript(child):
                    continue
                seg = ast.get_source_segment(text, child) or '' if isinstance(val, int) else ''
                if isinstance(val, int) and seg.strip().lower().startswith(('0x', '-0x', '+0x')):
                    continue
                line = lines[child.lineno - 1] if 0 < child.lineno <= len(lines) else ''
                if _is_math_context(line, val):
                    continue
                hits.append((rel, child.lineno, fn_name, val))

    for node in level(tree.body):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            visit_fn(node, node.name)
        elif isinstance(node, ast.ClassDef):
            for item in level(node.body):
                if isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    visit_fn(item, '%s.%s' % (node.name, item.name))
    return hits


def level(body):
    """The statements a module's or a class's own level runs: `body`'s, and those under its `if`, `try`, `with` and loops."""
    out = []
    for node in body:
        out.append(node)
        if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            for part in ('body', 'orelse', 'finalbody'):
                out += level(getattr(node, part, []))
            for handler in getattr(node, 'handlers', []):
                out += level(handler.body)
    return out


def scan_c(rel, raw):
    """[(rel, line, scope, value)] of the unnamed numbers in the functions of `rel`'s C `raw`."""
    first = raw.splitlines()[0] if raw else ''
    if token_budget.GENERATED in first:
        return []
    clean = _strip_c(raw)
    hits, depth, init_depth, pending_init = [], 0, None, False
    case_re = re.compile(r'^\s*case\s+\d+[uUlL]*\s*:')
    for ln, line in enumerate(clean.splitlines(), 1):
        s = line.strip()
        if s.startswith('#'):
            continue
        head = line.split('{', 1)[0]
        if depth == 0 and '=' in head:
            pending_init = True
        elif 'static' in head and 'const' in head and '=' in head:
            pending_init = True
        elif ';' in head and '{' not in line:
            pending_init = False
        opens, closes = line.count('{'), line.count('}')
        if init_depth is None and pending_init and opens > 0:
            init_depth = depth + 1
            pending_init = False
        if depth > 0 and init_depth is None:
            scan_line = case_re.sub('case:', line)
            for m in _C_NUM_RE.finditer(scan_line):
                tok = m.group(1)
                if tok.lower().startswith('0x'):
                    continue
                val = float(tok) if ('.' in tok or 'e' in tok.lower()) else int(tok)
                if _is_trivial_num(val):
                    continue
                if isinstance(val, int) and m.start() > 0 and scan_line[m.start() - 1] == '[':
                    continue
                if _is_math_context(scan_line, val):
                    continue
                hits.append((rel, ln, 'c_body', val))
        depth = max(0, depth + opens - closes)
        if init_depth is not None and depth < init_depth:
            init_depth = None
        if depth == 0 and ';' in line:
            pending_init = False
    return hits


def breaches():
    """Return `[(rel_path, line, scope, value)]` of unjustified inline numeric literals."""
    found = []
    for root in PY_ROOTS:
        full_root = os.path.join(REPO, *root.split('/'))
        for top, _dirs, names in os.walk(full_root):
            for name in sorted(names):
                if not name.endswith('.py') or name.endswith(UNREAD):
                    continue
                rel = os.path.relpath(os.path.join(top, name), REPO).replace(os.sep, '/')
                if rel in EXEMPT_PY:
                    continue
                found.extend(scan_py(rel, _text(rel)))
    exempt_c_low = {p.lower() for p in EXEMPT_C}
    for root in C_ROOTS:
        parts = root.split('/')
        full_root = os.path.join(REPO, *parts)
        if not os.path.isdir(full_root):
            alt = os.path.join(REPO, parts[0].capitalize(), *parts[1:])
            if os.path.isdir(alt):
                full_root = alt
        for top, _dirs, names in os.walk(full_root):
            for name in sorted(names):
                if not name.endswith('.c'):
                    continue
                rel = os.path.relpath(os.path.join(top, name), REPO).replace(os.sep, '/')
                if rel.lower() in exempt_c_low:
                    continue
                found.extend(scan_c(rel, _text(rel)))
    return sorted(found)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--check', action='store_true', help='exit 1 if any breach exists')
    args = parser.parse_args(argv)
    found = breaches()
    for rel, ln, scope, val in found:
        print('%s:%d (%s): inline literal %r' % (rel, ln, scope, val))
    if not found:
        print('magic_audit: clean (0 breaches)')
    return 1 if (args.check and found) else 0


if __name__ == '__main__':
    sys.exit(main())
