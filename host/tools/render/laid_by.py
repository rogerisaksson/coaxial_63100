"""What a drawing's solids are laid by, and what is kept is known by: its code and all it draws with.

    texts = laid_by.texts('tools.render.scooped')              # {a path under host/: its code}, the module's own and theirs, and the tables' texts

Of a module its code alone, its comments and its docstrings left out: a word told better builds nothing anew.
"""
import ast
import functools
import os

from tools import HOST
from tools.dev import host_map

#: Where a drawing is told: the drawings' own modules, the forms they are drawn to, and the tables a bought part's measures and a material's come from.
UNDER, TABLES = ('tools/render', 'machine/aircraft'), ('machine/library/inverters.toml', 'machine/library/materials.toml')


def _path(dotted):
    return os.path.join(HOST, *dotted.split('.')) + '.py'


def coded(text):
    """Python `text` as what it does: its comments and its docstrings left out."""
    tree = ast.parse(text)
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and ast.get_docstring(node, clean=False) is not None:
            node.body = node.body[1:] or [ast.Pass()]
    return ast.unparse(tree)


@functools.cache
def _read(dotted):
    """(a module's code, the modules under UNDER it imports)."""
    with open(_path(dotted), encoding='utf-8') as held:
        text = held.read()
    known = {name for name in _named() if name != dotted}
    return coded(text), tuple(host_map.imports(dotted.replace('.', '/') + '.py', dotted, ast.parse(text), known))


@functools.cache
def _named():
    """The dotted names of every module UNDER, its packages' own apart."""
    return frozenset((where + '/' + name[:-3]).replace('/', '.') for where in UNDER for name in os.listdir(os.path.join(HOST, where)) if name.endswith('.py') and not name.startswith('_'))


def texts(*modules):
    """{path under host/: its code} of `modules` and of all they import, each once, and the TABLES' texts."""
    out, waiting = {}, list(modules)
    while waiting:
        dotted = waiting.pop()
        path = dotted.replace('.', '/') + '.py'
        if path not in out:
            out[path], asked = _read(dotted)
            waiting += asked
    for path in TABLES:
        with open(os.path.join(HOST, path), encoding='utf-8') as held:
            out[path] = held.read()
    return dict(sorted(out.items()))
