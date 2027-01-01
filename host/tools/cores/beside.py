"""The tree's sources a module is read of, its own and those it imports, and what each holds now.

    paths = beside.of('coaxial.graphics.heliquad_moved', kept.SOURCES)      # those outside the folders a stamp tells
    beside.holds(paths[0])                                                  # its digest, '' where it is gone

A part's C is kept under a stamp of the folders its law and its cores stand in (`tools.cores.kept`). A drawing's function stands in
none of them: a source of it changed, what was kept of it before was taken still.
"""
import ast
import functools
import hashlib
import os
import sys

from tools import REPO

#: The folder the tree's modules are named from.
HOST = os.path.join(REPO, 'host')
#: How the file of a module ends past its name: one of its own, a package's.
ENDS = ('.py', os.path.join(os.sep, '__init__.py'))
#: What each file held as it was read last, by its path: (its size, its time, its digest).
_HELD: dict = {}


def holds(path):
    """The digest of what the file at `path` holds now, read anew where its size or its time moved; '' where it is gone."""
    try:
        st = os.stat(path)
        size, at, digest = _HELD.get(path, (None, None, ''))
        if (size, at) != (st.st_size, st.st_mtime_ns):
            with open(path, 'rb') as f:
                digest = hashlib.sha1(f.read()).hexdigest()
            _HELD[path] = st.st_size, st.st_mtime_ns, digest
        return digest
    except OSError:
        return ''


def _under(path, root):
    """Whether `path` lies under the folder `root`, as the file system tells paths apart."""
    return os.path.normcase(os.path.abspath(path)).startswith(os.path.normcase(os.path.abspath(root)) + os.sep)


def _run_as_loaded(tree):
    """The nodes of `tree` that run as its module is loaded: none inside a function."""
    todo = [tree]
    while todo:
        node = todo.pop()
        yield node
        if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            todo += ast.iter_child_nodes(node)


def _imported(path):
    """The modules the source at `path` imports as it is loaded, and what it takes of them, by name."""
    with open(path, encoding='utf-8') as f:
        nodes = list(_run_as_loaded(ast.parse(f.read())))
    whole = [alias.name for node in nodes if isinstance(node, ast.Import) for alias in node.names]
    taken = [(node.module, alias.name) for node in nodes if isinstance(node, ast.ImportFrom) and node.module for alias in node.names]
    return whole + [name for name, _what in taken] + ['%s.%s' % pair for pair in taken]


def _file(name, folder):
    """The source of the module `name` in host/ or in `folder`, None where neither holds one."""
    return next(filter(os.path.isfile, (os.path.join(top, *name.split('.')) + end for top in (HOST, folder) for end in ENDS)), None)


@functools.cache
def of(name, stamped):
    """The files the loaded module `name` is read of outside `stamped`, the same in every process."""
    out, todo = set(), [getattr(sys.modules.get(name), '__file__', None)]
    while todo:
        path = os.path.normcase(os.path.abspath(todo.pop() or ''))
        if path.endswith('.py') and path not in out and _under(path, REPO) and not any(_under(path, root) for root in stamped):
            out.add(path)
            todo += [_file(each, os.path.dirname(path)) for each in _imported(path)]
    return tuple(sorted(out))
