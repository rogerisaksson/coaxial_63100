"""Which numbers of a function need no name: an equation's, a solver's, or one its place already names.

    known = known_numbers.of_python(fn, lines)        # the ids of the numbers of a Python function that are known
    known = known_numbers.values(numbers)             # ... the values among a statement's `numbers` a known set explains
    known_numbers.marked(text)                        # what a comment or a docstring says is `known(<what>)`

A number written where it is used stays there where it can be told what it is (docs/CONSTANTS.md):

- an equation's own: every number of a set of EQUATIONS stands in the one statement - luma's three weights, the sRGB
  curve's four -, so none is taken for one by chance;
- a polynomial's: POLYNOMIAL or more coefficients nested in one variable (Horner's form), or as many numbers of FITTED
  digits or more in the one function: no hand sets a number to seven digits, a fit or a formula did;
- a hash's or a generator's: in a function that multiplies or folds (`^`) by a number past HASH, those, and what they are
  shifted by;
- one its place names: a parameter's default, a keyword's value (NAMED letters or more), how many `linspace` lays;
- one said to be: `known(<the equation, the solver, the shape>)` in a comment on its line or the line over it, or in the
  function's docstring for all of it.
"""
import ast
import math
import re
from typing import Any

#: Sets of numbers an equation, a solver or a standard states, each whole or not at all.
EQUATIONS = {
    'BT.601 luma': (0.299, 0.587, 0.114), 'BT.709 luma': (0.2126, 0.7152, 0.0722),
    'the sRGB curve': (0.04045, 12.92, 1.055, 2.4), 'the sRGB curve inverted': (0.0031308, 12.92, 1.055, 2.4),
    'a quintic smoothstep or a minimum jerk': (6.0, 15.0, 10.0), 'the minimum jerk, differentiated': (30.0, 60.0),
    "Runge-Kutta-Fehlberg's": (1932.0, 2197.0, 7200.0, 7296.0), "Simpson's 3/8": (0.375, 1.125),
    "Gauss-Legendre's three points": (0.7745966692414834, 0.5555555555555556, 0.8888888888888888),
    "Gauss-Legendre's two points": (0.5773502691896257,), "Huber's constant": (1.345,), "Tukey's biweight": (4.685,),
    'the median absolute deviation of a normal': (1.4826,), "a Gaussian's width at half its height": (2.3548200450309493,),
    'the golden ratio': (1.618033988749895,), 'the golden angle': (2.399963229728653,),
    'a quarter circle by one Bezier': (0.5522847498,), 'the Bark or the mel scale': (2595.0, 700.0),
    "Butterworth's third order": (0.2780598176, 0.4348297245), 'the Magnus formula': (17.62, 243.12),
    "Sutherland's air": (110.4, 1.458e-06), 'a Blackman window': (0.42, 0.5, 0.08), 'a Unix time in an NTP stamp': (2208988800.0,),
}
#: How near a float's written digits hold a set's number; a polynomial's coefficients, least; the least a hash folds by;
#: a name's letters, least, for its number to be named by it.
NEAR, POLYNOMIAL, HASH, NAMED, FITTED = 1e-7, 3, 1 << 16, 3, 7
SAID = re.compile(r'known\(([^()]*(?:\([^()]*\)[^()]*)*)\)')
SUMS, SHIFTS = (ast.Add, ast.Sub), (ast.LShift, ast.RShift, ast.BitAnd, ast.BitOr, ast.BitXor)
#: Calls whose last plain argument is how many samples they lay.
SAMPLED = frozenset({'linspace', 'geomspace', 'logspace'})
#: In C: a whole number multiplied or folded by, and what a value is shifted or masked by.
C_FOLDS, C_SHIFTS = re.compile(r'[*^]=?\s*\(?(\d+)[uUlL]*\b|\b(\d+)[uUlL]*\s*[*^]'), re.compile(r'(?:<<|>>|&)=?\s*(\d+)[uUlL]*\b')


def marked(text):
    """What `text` says is known, a string each."""
    return [what.strip() for what in SAID.findall(text) if len(what.strip()) >= NAMED]


def values(numbers):
    """The values among `numbers` that a set of EQUATIONS standing whole in them explains."""
    held = {abs(float(n)) for n in numbers}
    out = set()
    for of in EQUATIONS.values():
        found = {h for v in of for h in held if math.isclose(h, v, rel_tol=NEAR)}
        out |= found if len(found) >= len(set(of)) else set()
    return out


def _fitted(numbers):
    """The values among a function's `numbers` a fit or a formula gave: POLYNOMIAL or more of FITTED digits."""
    found = {abs(float(n)) for n in numbers if _digits(n) >= FITTED}
    return found if len(found) >= POLYNOMIAL else set()


#: A number as C writes one.
C_NUMBER = re.compile(r'(?<![\w.])(\d+\.\d*(?:[eE][-+]?\d+)?|\.\d+|\d+)')


def _digits(value):
    """The significant digits of `value` as written, a whole number's none: a count is no fit."""
    return 0 if float(value).is_integer() else len(repr(float(value)).split('e')[0].replace('.', '').strip('0'))


def in_c(body, numbers):
    """The values among the `numbers` of a C function's `body` that are known: an equation's, a fit's, a hash's."""
    folds = {float(a or b) for a, b in C_FOLDS.findall(body)}
    large = {v for v in folds if v > HASH}
    told = set().union(*(values([float(n) for n in C_NUMBER.findall(said)]) for said in body.split(';')))
    return told | _fitted(numbers) | large | ({float(v) for v in C_SHIFTS.findall(body)} if large else set())


def _numbers(node) -> list[Any]:
    return [n for n in ast.walk(node) if isinstance(n, ast.Constant) and type(n.value) in (int, float)]


#: A coefficient as it stands in a sum: a number, its sign. One chosen by a condition is a tuned value, no equation's.
PLAIN = (ast.Constant, ast.UnaryOp)


def _step(node, variable):
    """(the constant added, the variable, what it multiplies) of one Horner step `(rest * x) + c`, None where `node` is
    none, or is one in another `variable`."""
    if not (isinstance(node, ast.BinOp) and isinstance(node.op, SUMS)):
        return None
    for plain, product in ((node.left, node.right), (node.right, node.left)):
        if not (_numbers(plain) and isinstance(plain, PLAIN) and isinstance(product, ast.BinOp)
                and isinstance(product.op, ast.Mult)):
            continue
        for by, rest in ((product.left, product.right), (product.right, product.left)):
            if not _numbers(by) and variable in ('', ast.dump(by)):
                return plain, ast.dump(by), rest
    return None


def _horner(node):
    """The coefficients of `((a x + b) x + c) x + d` from its outermost sum down, in one variable."""
    out, variable, step = [], '', _step(node, '')
    while step:
        plain, variable, node = step
        out += _numbers(plain)
        step = _step(node, variable)
    out += _numbers(node) if variable and isinstance(node, PLAIN) else []
    return out if len(out) >= POLYNOMIAL else []


def _folded(fn):
    """The numbers of a hash or a generator: what it folds by past HASH, and what is shifted or masked beside."""
    folds = [n for n in ast.walk(fn) if isinstance(n, ast.BinOp) and isinstance(n.op, SHIFTS + (ast.Mult,))]
    large = [c for n in folds for c in (n.left, n.right) if isinstance(c, ast.Constant) and type(c.value) is int
             and c.value > HASH]
    if not large:
        return []
    return large + [c for n in folds if isinstance(n.op, SHIFTS) for c in (n.left, n.right) if isinstance(c, ast.Constant)]


def _defaults(args):
    """The numbers the defaults of a signature `args` state under a name that tells."""
    plain = args.posonlyargs + args.args
    pairs = list(zip(plain[len(plain) - len(args.defaults):], args.defaults)) + list(zip(args.kwonlyargs, args.kw_defaults))
    return [n for a, d in pairs if d is not None and len(a.arg) >= NAMED for n in _numbers(d)]


def _given(call):
    """The numbers a call states by a keyword's name that tells, or as how many samples it lays."""
    out = [n for k in call.keywords if k.arg and len(k.arg) >= NAMED and isinstance(k.value, (ast.Constant, ast.UnaryOp))
           for n in _numbers(k.value)]
    counted = getattr(call.func, 'attr', '') in SAMPLED and len(call.args) == len(SAMPLED)
    return out + (_numbers(call.args[-1]) if counted else [])


def _placed(fn):
    """The numbers of `fn` their place names: a parameter's default, a keyword's value, a count of samples, a power of
    two's bits."""
    signed = [n.args for n in ast.walk(fn) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda))]
    calls = [n for n in ast.walk(fn) if isinstance(n, ast.Call)]
    bits = [n.right for n in ast.walk(fn) if isinstance(n, ast.BinOp) and isinstance(n.op, ast.Pow)
            and isinstance(n.left, ast.Constant) and n.left.value == 2 and isinstance(n.right, ast.Constant)]     # known(a power of two)
    return [n for args in signed for n in _defaults(args)] + [n for call in calls for n in _given(call)] + bits


def _solved(fn, numbers):
    """The numbers of `fn` an equation, a fit or a polynomial explains."""
    fitted = _fitted([n.value for n in numbers])
    out = [n for n in numbers if abs(float(n.value)) in fitted]
    for said in [s for s in ast.walk(fn) if isinstance(s, ast.stmt) and not hasattr(s, 'body')]:
        own = _numbers(said)
        told = values([n.value for n in own])
        out += [n for n in own if abs(float(n.value)) in told]
    return out + [n for node in ast.walk(fn) if isinstance(node, ast.BinOp) for n in _horner(node)]


def _flagged(fn, lines):
    """The lines of `fn` a comment on them, or on the line over them, says are known."""
    return {at for at in range(fn.lineno, (fn.end_lineno or fn.lineno) + 1)
            if marked(lines[at - 1]) or at > 1 and lines[at - 2].strip().startswith('#') and marked(lines[at - 2])}


def of_python(fn, lines, placed=True):
    """The ids of the numbers of the Python function `fn`, its module's text `lines`, that are known; those their place
    names only where `placed`."""
    numbers = _numbers(fn)
    if marked(ast.get_docstring(fn) or ''):
        return {id(n) for n in numbers}
    said = _flagged(fn, lines)
    known = _solved(fn, numbers) + _folded(fn) + (_placed(fn) if placed else []) + [n for n in numbers if n.lineno in said]
    return {id(n) for n in known}
