"""The fields of a module's vectors by the code's own slices and ints: places and entries' names.

    at = fields.layout('machine.law.modal', 'SENSED')        # {field: slice} of the vector the robot's support senses
    of = fields.counted('machine.law.modal', 'SENSED')       # {field: the names its entries go by}
"""
import ast
import functools
import importlib
import inspect


def _targets(n):
    """The names the assignment `n` binds."""
    return [t.id for target in n.targets for t in ([target] if isinstance(target, ast.Name) else getattr(target, 'elts', []))
            if isinstance(t, ast.Name)]


def _spans(module, names, limit):
    """The slices `names` of `module` name, each within `limit`; None where one names none."""
    spans = [sp for sp in (_span(getattr(module, a, None)) for a in names) if sp is not None]
    return None if not names or len(spans) < len(names) or any(sp.start < 0 or sp.stop > limit for sp in spans) else spans


@functools.lru_cache(maxsize=None)
def layout(name, size, end=None):
    """{field: slice} of module `name`'s vector of `size` (the name of its size constant): the run of
    module-level assignments before the one binding `end` (else `size`), each binding slices or ints
    within the size, in rising offsets - an int a slice of one."""
    module = importlib.import_module(name)
    tree = ast.parse(inspect.getsource(module))
    stmts = [n for n in tree.body if isinstance(n, ast.Assign)]
    k = next(i for i, n in enumerate(stmts) if (end or size) in _targets(n))
    limit, out, floor = int(getattr(module, size)), {}, None
    for n in reversed(stmts[:k]):
        names = _targets(n)
        spans = _spans(module, names, limit)
        if spans is None or floor is not None and max(sp.stop for sp in spans) > floor:
            break
        floor = min(sp.start for sp in spans)
        out.update(zip(names, spans))
    return dict(sorted(out.items(), key=lambda kv: kv[1].start))


@functools.lru_cache(maxsize=None)
def counted(name, size, end=None):
    """{field: {'of': the tuple of names its entries are ('module.NAME'), 'each': their components}} of
    `layout(name, size, end)`'s fields whose definition counts one tuple of names - `len(X)` in it, or a
    constant counting one, through modules - its width a whole multiple of: by the code's own definitions,
    none guessed from a width. Names-major: an entry's components together."""
    module, out = importlib.import_module(name), {}
    for field, sp in layout(name, size, end).items():
        width = sp.stop - sp.start
        of = ['%s.%s' % k for k in _counts(module, field) if width % len(names_of('%s.%s' % k)) == 0]
        out.update({field: {'of': of[0], 'each': width // len(names_of(of[0]))}} if len(of) == 1 else {})
    return out


def names_of(qualified):
    """The tuple of names 'module.NAME' is."""
    module, _, attr = qualified.rpartition('.')
    return getattr(importlib.import_module(module), attr)


@functools.lru_cache(maxsize=None)
def _bound(name):
    """{name: the expression bound to it} of module `name`'s module-level assignments: a tuple of
    names each its element where the value is a tuple as long, else the whole value."""
    out = {}
    for n in [n for n in ast.parse(inspect.getsource(importlib.import_module(name))).body if isinstance(n, ast.Assign)]:
        for target in n.targets:
            elts = target.elts if isinstance(target, ast.Tuple) else [target]
            values = (n.value.elts if isinstance(n.value, ast.Tuple) and len(n.value.elts) == len(elts)
                      else [n.value] * len(elts))
            out.update({t.id: v for t, v in zip(elts, values) if isinstance(t, ast.Name)})
    return out


def _referred(module, node):
    """(the module, the name) a Name, or a module's Attribute, reads in `module`; else None."""
    inner = (getattr(module, node.value.id, None)
             if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) else None)
    return (module, node.id) if isinstance(node, ast.Name) else (inner, node.attr) if inspect.ismodule(inner) else None


def _len_of(node):
    """What `node` counts where it is `len(X)`: X; else None."""
    if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'len'):
        return None
    return node.args[0] if len(node.args) == 1 else None


def _is_names(value) -> bool:
    """Whether `value` is a tuple of names, one at least."""
    return isinstance(value, tuple) and bool(value) and all(isinstance(x, str) for x in value)


def _counts(module, attr, seen=frozenset()):
    """{(module name, name)} of the tuples of names the definition of `attr` in `module` counts:
    `len(X)` in it, or an int it reads whose own definition counts one."""
    seen, out = seen | {(module.__name__, attr)}, set()
    expr = _bound(module.__name__).get(attr)
    alias = None if expr is None else _referred(module, expr)
    if alias is not None and (alias[0].__name__, alias[1]) not in seen:
        return _counts(alias[0], alias[1], seen)
    for node in ast.walk(expr or ast.Pass()):
        counted_arg = _len_of(node)
        counting = counted_arg is not None
        ref = _referred(module, node if counted_arg is None else counted_arg)
        if ref is None:
            continue
        value, key = getattr(ref[0], ref[1], None), (ref[0].__name__, ref[1])
        out |= {key} if counting and _is_names(value) else set()
        deeper = not counting and isinstance(value, int) and not isinstance(value, bool) and key not in seen
        out |= _counts(ref[0], ref[1], seen) if deeper else set()
    return out


def _span(v):
    """A constant as the slice it names: a slice itself, an int one wide; else None."""
    import numpy as np
    if isinstance(v, slice) and isinstance(v.start, int) and isinstance(v.stop, int):
        return v
    if isinstance(v, (int, np.integer)) and not isinstance(v, bool):
        return slice(int(v), int(v) + 1)
    return None
