#!/usr/bin/env python3
"""A pool nothing holds, a solver with no cap, a heavy tool with no turn: a desk gone in seconds.

    from tools.dev import memory_static
    memory_static.finds(items)                     # [(path, line, what)] of (path, text) items as staged: the pre-commit's
    python -X utf8 host/tools/dev/memory_static.py # the tree as it stands; 1 where one bites

A mesh a size too fine, a grid told in mm for m, a flow's cells halved: each asks many times the memory of the run before it, all of it
in a few seconds, and a desk that has none left stands still till its power is cut. A thread that watches hears of it too late; what the
system itself refuses is refused at once. So in the tools' and the machine's own modules:

- a pool of processes is `background.pooled`'s, each worker held to what its work takes;
- a module that brings in what solves a field (FIELDS: a sparse matrix's factor, its iterations and its modes, a mesh's solve, a card's
  buffers) asks a cap itself: `background.held` first thing in a tool, `background.capped` in what a tool calls;
- a drawing tool that guards itself as it is started by hand is the desk's one heavy tool meanwhile (`tools.dev.heavy`): `background.guarded(gb, alone=True)`.
"""
import ast
import os
import pathlib
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST  # noqa: E402

#: The folders held, from the repository's root, and the one module that makes a pool.
FOLDERS, HOME = ('host/tools/', 'host/machine/'), 'host/tools/dev/background.py'
#: What makes a pool of processes, by its last name.
POOLS = frozenset({'ProcessPoolExecutor', 'Pool'})
#: What a module brings in to solve a field by, from where: any name where none is told.
FIELDS: dict[str, frozenset[str]] = {'scipy.sparse.linalg': frozenset(), 'skfem': frozenset({'solve', 'condense'}), 'cupy': frozenset(), 'wgpu': frozenset()}
#: What asks the system for a cap (`tools.dev.background`).
CAPS = frozenset({'held', 'capped', 'guarded'})
#: The folder whose tools build solids and solve fields, started by hand; a tool that waits for its cores and its commit in the ledger itself.
HEAVY, QUEUED = 'host/tools/render/', frozenset({'host/tools/render/pelvis_held.py'})
#: Pools of another kind, by module, with what holds them.
APART = {'host/tools/dev/run_tests.py': "the relay's batons in a container, whose own memory is the engine's"}


def _named(node: ast.Call) -> str:
    """The last name of what the call `node` calls, '' where it has none."""
    return node.func.attr if isinstance(node.func, ast.Attribute) else node.func.id if isinstance(node.func, ast.Name) else ''


def _brought(node: ast.Import | ast.ImportFrom) -> list[tuple[str, str]]:
    """[(module, name)] of what an import `node` brings in, a module whole as itself."""
    if isinstance(node, ast.ImportFrom):
        return [(node.module or '', alias.name) for alias in node.names]
    return [(alias.name, '') for alias in node.names]


def _solves(module, name):
    """Whether `name` of `module` solves a field."""
    return module in FIELDS and (not FIELDS[module] or name in FIELDS[module])


def _read(path, text):
    """The nodes of Python `text`; none for a path not held or a text that does not parse."""
    if path == HOME or path in APART or not (path.startswith(FOLDERS) and path.endswith('.py')):
        return []
    try:
        return list(ast.walk(ast.parse(text)))
    except SyntaxError:
        return []


def found(path, text):
    """[(path, line, what)] of each pool in Python `text` nothing holds, of the first solver it brings in where it asks no cap, and of each guard with no
    turn (`_turnless`)."""
    nodes = _read(path, text)
    calls = [node for node in nodes if isinstance(node, ast.Call)]
    pools = [(path, node.lineno, _named(node)) for node in calls if _named(node) in POOLS]
    imports = [node for node in nodes if isinstance(node, (ast.Import, ast.ImportFrom))]
    solvers = sorted((node.lineno, module) for node in imports for module, name in _brought(node) if _solves(module, name))
    asked = any(_named(node) in CAPS for node in calls)
    return pools + [(path, *solver) for solver in solvers[:1] if not asked] + _turnless(path, calls)


def _turnless(path, calls):
    """[(path, line, what)] of each guard a drawing tool puts itself under as it begins with no turn asked."""
    guards = [node for node in calls if isinstance(node.func, ast.Attribute) and ast.unparse(node.func) == 'background.guarded']
    return [(path, node.lineno, 'guarded with no turn: alone=True') for node in guards
            if path.startswith(HEAVY) and path not in QUEUED and 'alone' not in [word.arg for word in node.keywords]]


def finds(items):
    """`found` in each (path, text) of `items`."""
    return [row for path, text in sorted(items) for row in found(path, text)]


def _tree(root):
    """(path from `root`, text) of each Python file in FOLDERS."""
    for path in (path for folder in FOLDERS for path in pathlib.Path(root, folder).rglob('*.py')):
        yield path.relative_to(root).as_posix(), path.read_text(encoding='utf-8')


def main():
    hits = finds(_tree(os.path.dirname(HOST)))
    for hit in hits:
        print('%s:%d %s' % hit)
    return 1 if hits else 0


if __name__ == '__main__':
    sys.exit(main())
