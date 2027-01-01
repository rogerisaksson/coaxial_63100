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


def _imported(path):
    """The names of the modules the source at `path` imports, and of what it takes of them: those may be modules too."""
    with open(path, encoding='utf-8') as f:
        nodes = list(ast.walk(ast.parse(f.read())))
    whole = [alias.name for node in nodes if isinstance(node, ast.Import) for alias in node.names]
    taken = [(node.module, alias.name) for node in nodes if isinstance(node, ast.ImportFrom) and node.module for alias in node.names]
    return whole + [name for name, _what in taken] + ['%s.%s' % pair for pair in taken]


@functools.cache
def of(name, stamped):
    """The tree's sources that the loaded module `name` is read of outside the folders `stamped`, one through another; () of a module in one of those."""
    out, todo = set(), [name]
    while todo:
        path = getattr(sys.modules.get(todo.pop()), '__file__', None) or ''
        if path.endswith('.py') and path not in out and _under(path, REPO) and not any(_under(path, root) for root in stamped):
            out.add(path)
            todo += _imported(path)
    return tuple(sorted(out))
