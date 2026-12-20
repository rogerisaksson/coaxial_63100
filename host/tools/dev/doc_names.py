#!/usr/bin/env python3
"""A doc's `module.name` the tree no longer holds: docs/ and the README held to the code.

    python -X utf8 host/tools/dev/doc_names.py      # every such name the docs tell, the tree as staged
    doc_names.staged_hits()                         # those the index adds over HEAD: the pre-commit's

A dotted name in backticks - `rocker.heels`, `machine.rig.links.PORT` - is read as a module and a name: the longest head
of it some module of host/ is or ends in, and the name after it. A module holds it as `module_names` has a module hold
a name code reads of it (`module_names.gone`): at its top, a module under it, or any where the module is open. A head
no module ends in is not the code's (a struct's field, a file, a key), so it is passed by; so is a page a tool writes
(`named.generated`), held at its source. A function moved to a module of its own left 84 such names in the findings
and the README telling of where it no longer was.
"""
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import blobs, module_names
from tools.dev.named import generated

RULE = 'DOC_NAME_GONE'
#: The texts that tell of the code: the pages under docs/ and the README, each a pathspec of the tree.
DOCS = ('docs', 'README.md')
#: A dotted name in backticks, a call's parentheses after it passed by.
REF = re.compile(r'`([A-Za-z_]\w*(?:\.[A-Za-z_]\w*)+)(?:\([^`]*\))?`')
#: The ends a file's name has: a dotted name ending in one is a file, not a name a module holds.
FILES = frozenset(('py', 'c', 'h', 'md', 'lisp', 'toml', 'asc', 'ipynb', 'json', 'svg', 'txt', 'ps1', 'sh', 'yml',
                   'csv', 'png', 'fbx', 'step', 'stl', 'gif', 'elf', 'repl', 'resc', 'cfg', 'ini', 'log', 'html', 'js',
                   'xml'))


def _heads(parts, modules):
    """(the modules the longest head of `parts` names, joined by '|', the name after it), or None where none does."""
    for i in range(len(parts) - 1, 0, -1):
        head = '.'.join(parts[:i])
        hits = [m for m in modules if m == head or m.endswith('.' + head)]
        if hits:
            return '|'.join(sorted(hits)), parts[i]
    return None


def asks(text, modules):
    """[(line, 'module|module', name)] of the dotted names `text` tells, each of every module of `modules` its head
    names."""
    out = []
    for n, line in enumerate(text.splitlines(), 1):
        for ref in REF.findall(line):
            parts = ref.split('.')
            named = None if parts[-1].lower() in FILES else _heads(parts, modules)
            if named is not None:
                out.append((n, *named))
    return out


def gone(reads, docs):
    """[(path, line, 'module.name')] of `docs` {path: text} that the modules `reads` (`module_names.read`'s by path)
    hold none of; a page a tool writes passed by."""
    modules = sorted({module_names.module(p) for p in reads})
    told = {path: {'top': [], 'open': False, 'asks': asks(text, modules), 'sets': []} for path, text in docs.items()
            if not generated(text)}
    return [hit for hit in module_names.gone({**reads, **told}) if hit[0] in told]


def found(ref):
    """`gone` of commit `ref`'s tree, the index's where None."""
    code = blobs.listed(ref, ('.py',))
    pages = {path: blob for under in DOCS for path, blob in blobs.listed(ref, ('.md',), under).items()}
    reads = blobs.read('module_names', [module_names.__file__], module_names.read, [code])[0]
    held = blobs.texts(pages.values())
    return gone(reads, {path: held[blob] for path, blob in pages.items()})


def staged_hits():
    """The names the index leaves the docs telling of that its parents did not: by page and name, wherever the
    line."""
    if not any(p.endswith(('.py', '.md')) for p in blobs.git('diff', '--cached', '--name-only').splitlines()):
        return []
    now, *before = [found(ref) for ref in [None, *blobs.parents()]]
    had = {(path, what) for tree in before for path, _line, what in tree}
    return [{'rule': RULE, 'path': path, 'line': line, 'detail': '%s is no longer there' % what}
            for path, line, what in now if (path, what) not in had]


def main():
    hits = found(None)
    for path, line, what in hits:
        print('%s:%d %s is no longer there' % (path, line, what))
    print('%d names the docs tell that the tree no longer holds' % len(hits))
    return 1 if hits else 0


if __name__ == '__main__':
    sys.exit(main())
