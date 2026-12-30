#!/usr/bin/env python3
"""Every object that stands in two flags or more: walked whole by a test, or said to wait.

    python -X utf8 host/tools/dev/machines.py            # each such object, its flags and what holds it; 1 on a fault
    machines.staged_hits(items)                          # those the index adds, the rows it leaves behind: the pre-commit's

A state machine nobody wrote down is a few flags read together: each is set on its own, so they can disagree, and then the
object is in a state nobody thought of (docs/findings/states.md). A flag here is an attribute a method other than the maker
sets to a state - True, None, 0, a word, a NAME - and a condition reads, or a dict's key set and read so in one module, by
its name or through `get`. One
value says as much with no state too many; an object that needs two is walked: every word told in every state it comes to
(tests/walked_kit.py). `machines_rows.py` says which test walks which, and which wait: a list that only grows shorter.
What it does not see: flags one object sets on another, a module's globals, C's statics - what one function does with
those, moves.py counts.
"""
import ast
import collections
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import blobs, readme
from tools.dev.hot_reader import DEFS
from tools.dev.module_names import UNDER
from tools.dev.machines_rows import WAITING, WALKED

RULE, APART = 'MACHINE', '/tests/'
#: The page the rows lie on, and the name of those that wait there.
ROWS, WAITS = 'host/tools/dev/machines_rows.py', 'WAITING'
#: The whole numbers that say a state and no quantity - a 0.0 is a quantity's -; the flags that make a machine; what a dict's name ends on here.
STATES, FLAGS, DICT = (0, 1, -1), 2, '[]'
#: The nodes that set, and those that ask by their `test`; an `and` or an `or` asks whole.
SETS, ASKS = (ast.Assign, ast.AnnAssign, ast.AugAssign), (ast.If, ast.While, ast.IfExp, ast.Assert)


def _state(node):
    """Whether `node` is a value that says a state: a constant, or a NAME of one."""
    if isinstance(node, ast.Constant):
        return node.value is None or isinstance(node.value, (bool, str)) or (type(node.value) is int and node.value in STATES)
    name = node.id if isinstance(node, ast.Name) else node.attr if isinstance(node, ast.Attribute) else ''
    return len(name) > 1 and name.isupper()


def _own(node):
    """The attribute of self that `node` is, or None."""
    held = node.value if isinstance(node, ast.Attribute) else None
    return node.attr if isinstance(held, ast.Name) and held.id == 'self' else None


def _kept(node):
    """(a dict's name, its key) that `node` is - the key by its name, or asked through `get` - or None. Read through `get`
    alone a flag went unseen: the errand's steering stood in two such, and told a robot a turn, an arc and a stand in three
    seconds."""
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == 'get' and node.args:
        held, key = node.func.value, node.args[0]
    elif isinstance(node, ast.Subscript):
        held, key = node.value, node.slice
    else:
        return None
    if not (isinstance(key, ast.Constant) and isinstance(key.value, str)):
        return None
    name = held.id if isinstance(held, ast.Name) else _own(held)
    return name and (name + DICT, key.value)


def _set(node):
    """[(a target, its value or None where that is no one node)] of the statement `node`."""
    if not isinstance(node, ast.Assign):
        return [(node.target, node.value if isinstance(node, ast.AnnAssign) else None)]
    pairs = []
    for target in node.targets:
        if isinstance(target, ast.Tuple):
            value = node.value
            whole = value.elts if isinstance(value, ast.Tuple) and len(value.elts) == len(target.elts) else None
            pairs += zip(target.elts, whole or [None] * len(target.elts))
        else:
            pairs.append((target, node.value))
    return pairs


def _says(value):
    """Whether `value` is a state's, on either side of a choice."""
    sides = (value.body, value.orelse) if isinstance(value, ast.IfExp) else (value,)
    return any(side is not None and _state(side) for side in sides)


class _Flags:

    """What the functions told so far set and ask: the ways each name is set, those a state sets late, those read."""

    def __init__(self, which):
        self.which, self.ways, self.late, self.read = which, collections.defaultdict(set), set(), set()

    def told(self, sets, asks, maker):
        """A function's (target, value) `sets` and the nodes its conditions hold, `asks`; a `maker`'s states none set late."""
        for target, value in sets:
            name = self.which(target)
            if name is not None:
                says = value is not None and _says(value)
                self.ways[name].add(ast.dump(value) if value is not None and says else '')
                self.late |= {name} if says and not maker else set()
        self.read |= {self.which(node) for node in asks} - {None}

    def found(self):
        """The flags, in order: set to a state by another than the maker, set in more ways than one, asked."""
        return sorted(name for name in self.late & self.read if len(self.ways[name]) > 1)


def _functions(body, cls=None):
    """(the class it is a method of or None, function) of the statements `body`, one inside another the outer's own."""
    for node in body:
        if isinstance(node, DEFS):
            yield cls, node
        elif isinstance(node, ast.ClassDef):
            yield from _functions(node.body, node)
        elif isinstance(node, (ast.If, ast.Try)):
            yield from _functions(node.body + node.orelse, cls)


def machines(path, text):
    """{'path:Class' or 'path:dict[]': (its flags, its line)} of those of `text` that keep where they stand in FLAGS or more."""
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return {}
    classes, dicts, keys = collections.defaultdict(lambda: _Flags(_own)), _Flags(_kept), collections.defaultdict(list)
    for cls, function in _functions(tree.body):
        sets, asks = [], []
        for node in ast.walk(function):
            if isinstance(node, SETS):
                sets += _set(node)
            elif isinstance(node, ASKS):
                asks += ast.walk(node.test)
            elif isinstance(node, ast.BoolOp):
                asks += ast.walk(node)
        dicts.told(sets, asks, False)
        if cls is not None:
            classes[cls].told(sets, asks, function.name == '__init__')
    for name, key in dicts.found():
        keys[name].append(key)
    found = {**{cls.name: (own.found(), cls.lineno) for cls, own in classes.items()}, **{name: (kept, 1) for name, kept in keys.items()}}
    return {'%s:%s' % (path[len(UNDER):], name): kept for name, kept in found.items() if len(kept[0]) >= FLAGS}


def _read(path):
    return path.startswith(UNDER) and path.endswith('.py') and APART not in path


def waiting(text):
    """{a name: 1} of those that wait on the rows' page `text`."""
    laid = {n.target.id: n.value for n in ast.parse(text).body if isinstance(n, ast.AnnAssign) and isinstance(n.target, ast.Name)}
    told = laid.get(WAITS)
    return dict.fromkeys(ast.literal_eval(told), 1) if told is not None else {}


def longer(text, before):
    """The names the rows' page `text` lets wait beside those the same page of the commits `before` did."""
    return sorted(blobs.grown(waiting(text), [waiting(was) for was in before])) if before else []


def _committed():
    """The rows' page as the commits before the next hold it, none where none does."""
    return [blobs.git('show', '%s:%s' % (ref, ROWS)) for ref in blobs.parents() if blobs.git('ls-tree', ref, ROWS)]


def _judged(path, text):
    """({its machines: (flags, line)}, [{rule, path, line, detail}]) of `path`'s `text`: a machine no row names, a row that
    names none, and on the rows' page a name let wait that did not before."""
    found = machines(path, text) if _read(path) else {}
    rows = {name for name in (*WALKED, *WAITING) if name.startswith(path[len(UNDER):] + ':')}
    told = [(line, '%s stands in %s' % (name.split(':')[1], ', '.join(flags))) for name, (flags, line) in sorted(found.items())
            if name not in rows]
    told += [(1, '%s is no machine now: its row in machines_rows.py goes' % name.split(':')[1]) for name in sorted(rows - set(found))]
    told += [(1, '%s waits, and did not: walk it' % name) for name in (longer(text, _committed()) if path == ROWS else ())]
    return found, [dict(rule=RULE, path=path, line=line, detail=detail) for line, detail in told]


def staged_hits(items):
    """The faults of `items`, (path, text) each as staged (`_judged`)."""
    return [hit for path, text in items for hit in _judged(path, text)[1]]


def judged(tree):
    """({every machine of `tree`: its flags}, the faults said, a row of a file that is gone with them)."""
    found, faults = {}, []
    for path in filter(_read, tree.under(UNDER, '.py')):
        kept, hits = _judged(path, tree.read(path))
        found.update({name: flags for name, (flags, _line) in kept.items()})
        faults += ['%s: %s' % (path, hit['detail']) for hit in hits]
    return found, faults + sorted('%s is gone: its row in machines_rows.py goes' % name for name in (*WALKED, *WAITING)
                                  if UNDER + name.split(':')[0] not in tree.paths)


def main():
    found, faults = judged(readme.Tree())
    for name, flags in sorted(found.items(), key=lambda row: (-len(row[1]), row[0])):
        print('%-62s %-24s %s' % (name, WALKED.get(name, 'waits' if name in WAITING else 'NOT ENTERED'), ', '.join(flags)))
    print('\n'.join([*faults, '%d machines, %d walked, %d wait' % (len(found), len(WALKED), len(WAITING))]))
    return int(bool(faults))


if __name__ == '__main__':
    sys.exit(main())
