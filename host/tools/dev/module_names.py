#!/usr/bin/env python3
"""A name read of a module that no longer holds it, held at the commit that took the name away.

    python -X utf8 host/tools/dev/module_names.py           # every such read of the tree as staged
    module_names.staged_hits()                              # those the index adds over HEAD: the pre-commit's

A function moved to a module of its own takes its imports with it, and a page that read `sprung.mechatronics` through
the module it left broke on CI's sixth job: the file that breaks is not the file that changes, so neither the linter
nor pyright, each asked of the changed files, says a word. Every Python file of host/ is read once a blob
(tools/dev/blobs.py): the names its top holds, and each `module.name` and `from module import name` it asks, the module
by the import nearest in scope. A module with a `__getattr__`, a star import or its names laid by `globals()` is taken to
hold any; a name another file sets on it, too. A name bound to anything but an import is no module's. Code a child
process is handed as text (`python -c`, a CHILD's lines) asks as the file itself does: a rename of 600 names left two
such children dying at their import.
"""
import ast
import os
import re
import sys
import textwrap

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import blobs

RULE, UNDER = 'NAME_GONE', 'host/'
#: How a text tells it may be code: it imports.
IMPORT = re.compile(r'\bimport \w')
#: The file a folder is imported as a package by.
PACKAGE = '/__init__.py'
#: How a test kit's file ends.
KIT = '_kit.py'
SCOPES = (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)
#: What a `try:`, an `if` or a `with` at a module's top holds its own statements in.
BODIES = ('body', 'orelse', 'finalbody')


def _module(path):
    """The dotted name `path` is imported by from host/."""
    name = path[len(UNDER):-len('.py')].replace('/', '.')
    return name[:-len('.__init__')] if name.endswith('.__init__') else name


def _from(node, home):
    """The module `node`, a `from` import in the package `home`, names: its dots taken up from there."""
    parts = home.split('.')[:len(home.split('.')) - node.level + 1] if node.level else []
    return '.'.join(parts + [node.module] * bool(node.module))


def _imports(node, home):
    """[(name bound, the module or the `module.name` it stands for)] of one import statement in the package `home`."""
    if isinstance(node, ast.Import):
        return [(a.asname or a.name.split('.')[0], a.name if a.asname else a.name.split('.')[0]) for a in node.names]
    return [(a.asname or a.name, '%s.%s' % (_from(node, home), a.name)) for a in node.names]


def _bound(scope, home):
    """{name: what it stands for in `scope`'s own body, None anything but an import}, its inner functions' own left out."""
    names, left = {}, list(ast.iter_child_nodes(scope))
    while left:
        node = left.pop()
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            for name, told in _imports(node, home):
                names.setdefault(name, set()).add(told)
        elif isinstance(node, (*SCOPES, ast.ClassDef)):
            names.setdefault(getattr(node, 'name', ''), set()).add(None)
            left += getattr(node, 'decorator_list', [])
        else:
            name = (node.arg if isinstance(node, ast.arg)
                    else node.id if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store)
                    else node.name if isinstance(node, ast.ExceptHandler) else None)
            if name:
                names.setdefault(name, set()).add(None)
            left += list(ast.iter_child_nodes(node))
    return names


def _laid(node):
    """Whether `node` lays names through `globals()`: an item set on it, or its update."""
    on = getattr(node, 'value', None)
    written = isinstance(getattr(node, 'ctx', None), ast.Store) or getattr(node, 'attr', '') == 'update'
    return written and isinstance(on, ast.Call) and getattr(on.func, 'id', '') == 'globals'


def _open(tree):
    """Whether `tree`'s module may hold a name its text does not show."""
    return (any(isinstance(n, ast.FunctionDef) and n.name == '__getattr__' for n in tree.body)
            or any((isinstance(n, ast.ImportFrom) and any(a.name == '*' for a in n.names)) or _laid(n)
                   for n in ast.walk(tree)))


def _asked(node, scopes):
    """(module, name) of `node`, an attribute read off a name `scopes` (outermost first) bind to imports alone; None."""
    if not isinstance(node, ast.Attribute) or not isinstance(node.value, ast.Name):
        return None
    told = next((bound[node.value.id] for bound in reversed(scopes) if node.value.id in bound), {None})
    modules = [module for module in told if module is not None]
    return ('|'.join(sorted(modules)), node.attr) if len(modules) == len(told) else None


def _told(node):
    """The code the text `node` is, its lines as the file numbers them; None where it is none that imports."""
    if not (isinstance(node, ast.Constant) and isinstance(node.value, str) and IMPORT.search(node.value)):
        return None
    try:
        code = ast.parse(textwrap.dedent(node.value).strip('\n'))
    except SyntaxError:
        return None
    return ast.increment_lineno(code, node.lineno - 1 + (node.value.startswith('\n')))


def _asks(tree, home):
    """(what `tree`, a file's or a child's code in the package `home`, asks of other modules [(line, module, name)], what it
    sets on them)."""
    asks, sets = [], []
    left = [(tree, [_bound(tree, home)])]
    while left:
        node, scopes = left.pop()
        for child in ast.iter_child_nodes(node):
            left.append((child, [*scopes, _bound(child, home)] if isinstance(child, SCOPES) else scopes))
        if isinstance(node, ast.ImportFrom):
            asks += [(node.lineno, _from(node, home), a.name) for a in node.names if a.name != '*']
        told = _asked(node, scopes)
        if told and isinstance(node, ast.Attribute):
            (asks if isinstance(node.ctx, ast.Load) else sets).append((node.lineno, *told))
    return asks, sets


def read(path, text):
    """What the rule keeps of one file: its `top` names, whether it is `open`, what it `asks` [(line, module, name)] and
    what it `sets` on another module, what its children's code asks and sets with it."""
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return {'top': [], 'open': True, 'asks': [], 'sets': []}
    said = {name for node in ast.walk(tree) if isinstance(node, ast.Global) for name in node.names}
    home = _module(path) if path.endswith(PACKAGE) else _module(path).rpartition('.')[0]
    planted = path.endswith(KIT)                                        # a kit's texts are faults planted for a rule
    children = [(code, '') for code in map(_told, () if planted else ast.walk(tree)) if code is not None]
    found = [_asks(code, at) for code, at in [(tree, home), *children]]
    return {'top': sorted({*_bound(tree, home), *said}), 'open': _open(tree),
            'asks': sorted({tuple(ask) for asks, _sets in found for ask in asks}),
            'sets': sorted({(module, name) for _asks_, sets in found for _line, module, name in sets})}


def gone(reads):
    """[(path, line, 'module.name')] of `reads` {path: `read`}: each name asked of a module of the tree that holds none
    such."""
    held = {_module(path): row for path, row in reads.items()}
    laid = {(module, name) for row in reads.values() for module, name in row['sets']}

    def holds(module, name):
        row = held.get(module)
        return (row is None or row['open'] or name in row['top'] or name.startswith('__')
                or '%s.%s' % (module, name) in held or (module, name) in laid)
    return sorted((path, line, '%s.%s' % (module, name)) for path, row in reads.items() for line, module, name in row['asks']
                  if not any(holds(one, name) for one in module.split('|')))


def grown(now, before):
    """The hits of `now`, its `gone`, that stood in none of `before`, its parents': by file and name, wherever the line."""
    had = {(path, what) for tree in before for path, _line, what in tree}
    return [{'rule': RULE, 'path': path, 'line': line, 'detail': '%s is no longer there' % what}
            for path, line, what in now if (path, what) not in had]


def _gone(refs):
    trees = [blobs.listed(ref, ('.py',)) for ref in refs]
    return [gone(reads) for reads in blobs.read('module_names', [__file__], read, trees)]


def staged_hits():
    """The reads the index breaks: over the commit it will stand on, or over both a merge joins."""
    if not any(p.endswith('.py') for p in blobs.git('diff', '--cached', '--name-only').splitlines()):
        return []
    now, *before = _gone([None] + blobs.parents())
    return grown(now, before)


def between(a, b):
    """The reads the way from commit `a` to commit `b` broke."""
    was, now = _gone([a, b])
    return grown(now, [was])


def main():
    found = _gone([None])[0]
    for row in found:
        print('%s:%d %s' % row)
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())
