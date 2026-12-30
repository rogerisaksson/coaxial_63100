#!/usr/bin/env python3
"""Audit control-law and firmware functions for unjustified inline magic numeric literals."""
import argparse
import ast
import collections
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import known_numbers, power10, token_budget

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
    if not isinstance(v, float):
        return True
    if av in TRIVIAL_FLOATS or _is_pow10(av):
        return True
    if math.isfinite(av) and av == int(av) and _is_pow2_or_mask(int(av)):
        return True
    return False


#: Textbook formulas' numbers, each allowed beside what its line then holds, any of these: 20 in decibels, the golden
#: ratio's 5, a central difference's double step, the xorshift's shifts.
TEXTBOOK = {20.0: ('log10', 'LN10', 'power(10.0', 'exp'), 5.0: ('sqrt(5.0)',), 2e-3: ('1e-3',), 2e-9: ('1e-9',),
            **dict.fromkeys((11, 12, 25, 27), ('^=', '0x2545F4914F6CDD1D'))}


def _is_math_context(line, v):
    """Whether `v` is a textbook formula's number on its `line` (TEXTBOOK); 17 the xorshift's beside both its marks."""
    av = abs(v)
    return any(mark in line for mark in TEXTBOOK.get(av, ())) or (
        av == 17 and '^=' in line and '>>' in line)                             # known(Marsaglia's xorshift)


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


def _indexing(tree):
    """The ids of the nodes of `tree` that stand in a subscript: an index, a slice's end, a tuple's of them."""
    left, found = [n.slice for n in ast.walk(tree) if isinstance(n, ast.Subscript)], set()
    while left:
        node = left.pop()
        found.add(id(node))
        if isinstance(node, (ast.Slice, ast.Tuple, ast.UnaryOp)):
            left += list(ast.iter_child_nodes(node))
    return found


def _functions(tree):
    """[(its name, its node)] of a module's functions and its classes' methods, those under an `if` or a `try` too."""
    out = []
    for node in level(tree.body):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            out.append((node.name, node))
        elif isinstance(node, ast.ClassDef):
            out += [('%s.%s' % (node.name, f.name), f) for f in level(node.body)
                    if isinstance(f, (ast.FunctionDef, ast.AsyncFunctionDef))]
    return out


def scan_py(rel, text):
    """[(rel, line, scope, value)] of the unnamed numbers in the functions of `rel`'s Python `text`."""
    lines = text.splitlines()
    if lines and token_budget.GENERATED in lines[0]:
        return []
    tree = ast.parse(text, rel)
    indexing, hits = _indexing(tree), []

    def allowed(node):
        """Whether the whole number `node` stands where it needs no name: an index, or a hex literal."""
        seg = ast.get_source_segment(text, node) or ''
        return id(node) in indexing or seg.strip().lower().startswith(('0x', '-0x', '+0x'))
    for name, fn in _functions(tree):
        numbers = [n for n in ast.walk(fn) if isinstance(n, ast.Constant) and type(n.value) in (int, float)
                   and not _is_trivial_num(n.value)]
        known = known_numbers.of_python(fn, lines, placed=not held(rel)) if numbers else set()
        hits += [(rel, n.lineno, name, n.value) for n in numbers if id(n) not in known
                 and not (isinstance(n.value, int) and allowed(n)) and not _is_math_context(lines[n.lineno - 1], n.value)]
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


#: How many lines over a C function's body its signature and its comment may take.
HEAD = 24
#: A `case`'s own number: a label, not a value.
CASE = re.compile(r'^\s*case\s+\d+[uUlL]*\s*:')


def _opens_table(line, head, depth, pending):
    """Whether a brace after `line`'s `head` opens an initialiser: an assignment at file scope or of a `static const`, or
    one `pending` from a line before."""
    if '=' in head and (depth == 0 or 'static' in head and 'const' in head):
        return True
    return pending and not (';' in head and '{' not in line)


def _in_bodies(clean):
    """(line, its text) of each line of a C text inside a function, a table's initialiser left out."""
    depth, table, pending = 0, None, False
    for ln, line in enumerate(clean.splitlines(), 1):
        if line.strip().startswith('#'):
            continue
        opens, closes = line.count('{'), line.count('}')
        pending = _opens_table(line, line.split('{', 1)[0], depth, pending)
        if table is None and pending and opens > 0:
            table, pending = depth + 1, False
        if depth > 0 and table is None:
            yield ln, CASE.sub('case:', line)
        depth = max(0, depth + opens - closes)
        table = None if table is not None and depth < table else table
        pending = pending and not (depth == 0 and ';' in line)


def _c_numbers(line):
    """The numbers of a C `line` that need a name: none in hex, an index, a formula's own or trivial."""
    for m in _C_NUM_RE.finditer(line):
        tok = m.group(1)
        if tok.lower().startswith('0x'):
            continue
        val = float(tok) if ('.' in tok or 'e' in tok.lower()) else int(tok)
        indexed = isinstance(val, int) and m.start() > 0 and line[m.start() - 1] == '['
        if not (_is_trivial_num(val) or indexed or _is_math_context(line, val)):
            yield val


def scan_c(rel, raw):
    """[(rel, line, scope, value)] of the unnamed numbers in the functions of `rel`'s C `raw`."""
    if token_budget.GENERATED in raw.split('\n', 1)[0]:
        return []
    lines, rows = raw.splitlines(), collections.defaultdict(list)
    spans = [(first, last) for _name, first, last, _head, _body in power10.functions(raw)]
    for ln, line in _in_bodies(power10.blanked(raw)):
        span = next((span for span in spans if span[0] <= ln <= span[1]), (ln, ln))
        rows[span] += [(ln, val) for val in _c_numbers(line)]
    return [(rel, ln, 'c_body', val) for span in sorted(rows) for ln, val in _unknown(lines, span, rows[span])]


def _unknown(lines, span, numbers):
    """Those of the C function's `numbers` [(line, value)], its body `span` of `lines`, that nothing says are known."""
    over = []
    for line in reversed(lines[max(0, span[0] - 1 - HEAD):span[0] - 1]):                   # its signature, its comment
        if line.startswith('}'):
            break
        over.append(line)
    if known_numbers.marked('\n'.join(reversed(over))):
        return []
    told = known_numbers.in_c('\n'.join(lines[span[0] - 1:span[1]]), [val for _ln, val in numbers])
    return [(ln, val) for ln, val in numbers if abs(float(val)) not in told
            and not known_numbers.marked('\n'.join(lines[max(0, ln - 2):ln]))]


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
        alt = os.path.join(REPO, parts[0].capitalize(), *parts[1:])
        if not os.path.isdir(full_root) and os.path.isdir(alt):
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
