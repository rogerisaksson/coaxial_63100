#!/usr/bin/env python3
"""Static leak rules: a handle, process, folder or thread let go, a queue unbounded, a glue reference.

    from tools.dev import leak_static
    hits = leak_static.staged_hits(items)          # (path, text) each, as staged: the pre-commit's
    held, apart = leak_static.past(hits)           # those past their file's row in APART, and those within
    python -X utf8 host/tools/dev/leak_static.py   # the rules on the tree as it stands; 1 where one bites

Each hit a {rule, path, line, detail}:

- LEAK_OPEN: a file, socket, temporary file, archive, database or map made (MADE) and not held: a `with` item
  (an ExitStack's too), ended in a `finally` of the function that made it - or in a catch-all that re-raises, the
  `try` ending it as well -, returned or yielded, or kept on an object whose class ends it and has a `close` or
  `__exit__` (a module's own holder, by a function it registers with `atexit`). One handed straight to a call
  (`json.load(open(p))`) or read as made leaks.
- LEAK_PROC: a `subprocess.Popen` held alike - waited or killed. One started apart by design - a console or none of
  its own (DETACHED), or a session of its own and let go at once (SESSION) - is meant to outlive its starter.
- LEAK_TEMP: a `tempfile.mkdtemp()` no `rmtree` of it in a `finally` removes, neither returned nor owned.
- LEAK_THREAD: a `threading.Thread` or `Timer` neither daemon nor joined.
- LEAK_QUEUE: a queue of any module (QUEUES) or a `collections.deque` with no bound, in long-running code (LONG);
  one whose bound is wrong by design is in UNBOUNDED with its reason.
- LEAK_PYREF: the CPython glue's C (tools/dev/leak_glue.py): a reference made, another call before its NULL test.

The files round 7 (fix/round7) rewrites, and the glue's C the MISRA lanes own, keep their hits in APART, a row a
file and rule: told, never stopping a commit up to the row (`past`); test_depends holds each row to its count.
"""
import ast
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import hot_static, leak_glue
from tools.dev.leak_static_rules import (APART, DETACHED, ENDING, ENDS, LONG, MADE, NAMED, PASSED, QUEUES,
                                         SESSION, UNBOUNDED)



def _names(tree, nodes):
    """{a name the module binds by import or definition: what it names, dotted}."""
    names = {}
    for node in nodes:
        if isinstance(node, ast.Import):
            names.update({a.asname: a.name for a in node.names if a.asname})
        elif isinstance(node, ast.ImportFrom) and node.module and not node.level:
            names.update({a.asname or a.name: node.module + '.' + a.name for a in node.names})
    names.update({n.name: '.' + n.name for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))})
    return names


def _dotted(node, names):
    """A callee as the module names it, dotted, an alias read back; '' where it is no name."""
    parts = []
    while isinstance(node, ast.Attribute):
        parts.append(node.attr)
        node = node.value
    if not isinstance(node, ast.Name):
        return ''
    return '.'.join([names.get(node.id, node.id)] + parts[::-1])


def _rule(call, names):
    dotted = _dotted(call.func, names)
    return 'LEAK_QUEUE' if dotted.rpartition('.')[2] in QUEUES else MADE.get(dotted)


def _given(call, at, word):
    """The value `call` is given as its argument `word` or at place `at`; None where not given."""
    return next((k.value for k in call.keywords if k.arg == word),
                call.args[at] if at is not None and len(call.args) > at else None)


def _no(value):
    """Whether an argument's value says no: False, None, 0 or below."""
    return isinstance(value, ast.Constant) and (value.value in (False, None) or (
        isinstance(value.value, (int, float)) and value.value <= 0))


def _unbounded(call, names):
    """Whether a queue or deque `call` makes has no bound."""
    kind = _dotted(call.func, names).rpartition('.')[2]
    if kind == 'SimpleQueue':
        return True
    value = _given(call, 1, 'maxlen') if kind == 'deque' else _given(call, 0, 'maxsize')
    return value is None or _no(value)


def _up(tree):
    """{each node of `tree`: the node it stands in}, in one pass."""
    up, todo = {}, [tree]
    while todo:
        node = todo.pop()
        for child in ast.iter_child_nodes(node):
            up[child] = node
            todo.append(child)
    return up


def _scope(node, up):
    """(the function or module `node` stands in, the class that function is a method of or None)."""
    while not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Module)):
        node = up[node]
    owner = up.get(node)
    return node, owner if isinstance(owner, ast.ClassDef) else None


def _is(node, name):
    """Whether `node` is `name` as written: a bare name, `self.attr`, `holder[0]`."""
    if isinstance(node, ast.Name):
        return node.id == name
    return isinstance(node, (ast.Attribute, ast.Subscript)) and not name.isidentifier() and ast.unparse(node) == name


def _in(node, name):
    """Whether `node` is `name`, or a tuple or list holding it."""
    return _is(node, name) or isinstance(node, (ast.Tuple, ast.List)) and any(_is(e, name) for e in node.elts)


def _ends(node, names, rule, handed):
    """Whether the call `node` ends what one of `names` holds."""
    f = node.func
    if isinstance(f, ast.Attribute) and f.attr in ENDS[rule] and any(_is(f.value, n) for n in names):
        return True
    return bool(handed or ENDING.search(_dotted(f, {}))) and any(_in(a, n) for a in node.args for n in names)


def _ended_each(node, names, rule, handed):
    """Whether the comprehension `node` ends each."""
    return any(isinstance(g.target, ast.Name) and any(_in(g.iter, n) for n in names)
               and _ended([node.elt], [g.target.id], rule, handed) for g in node.generators)


def _ended(stmts, names, rule, handed=False):
    """Whether `stmts` end what one of `names` holds: a call of ENDS on it, a call named for an end (ENDING) taking it
    - any call taking it where `handed`: a `finally`'s, a catch-all's -, or a loop over it that ends each."""
    for node in (n for s in stmts for n in ast.walk(s)):
        if isinstance(node, ast.Call):
            ended = _ends(node, names, rule, handed)
        elif isinstance(node, ast.For):
            ended = (isinstance(node.target, ast.Name) and any(_in(node.iter, n) for n in names)
                     and _ended(node.body, [node.target.id], rule, handed))
        else:
            ended = isinstance(node, (ast.ListComp, ast.SetComp, ast.GeneratorExp)) and _ended_each(node, names, rule, handed)
        if ended:
            return True
    return False


def _bound(assign, value):
    """The targets of `assign` that take `value`: a target whole, or its place where both sides are tuples."""
    out = []
    for t in assign.targets if isinstance(assign, ast.Assign) else [assign.target]:
        if assign.value is value:
            out.append(t)
        elif (isinstance(assign.value, (ast.Tuple, ast.List)) and isinstance(t, (ast.Tuple, ast.List))
              and value in assign.value.elts and len(t.elts) == len(assign.value.elts)):
            out.append(t.elts[assign.value.elts.index(value)])
    return out


def _aliases(scope, name):
    """`name` and each name `scope` copies it to (`x = self.attr`, `x, y = self.attr, z`)."""
    out = [name]
    for n in ast.walk(scope):
        if isinstance(n, ast.Assign):
            for v in (n.value.elts if isinstance(n.value, (ast.Tuple, ast.List)) else [n.value]):
                out += [t.id for t in _bound(n, v) if _is(v, name) and isinstance(t, ast.Name)]
    return out


def _owned(attr, rule, cls):
    """Whether the class `cls` ends what `self.attr` holds: a method of it ends that, or the thread is set daemon;
    a handle's, a process's and a folder's class has a `close` or `__exit__` of its own."""
    if cls is None:
        return False
    fns = [f for f in cls.body if isinstance(f, (ast.FunctionDef, ast.AsyncFunctionDef))]
    if rule != 'LEAK_THREAD' and not {f.name for f in fns} & {'close', '__exit__'}:
        return False
    for f in fns:
        names = _aliases(f, 'self.' + attr)
        if _ended(f.body, names, rule) or rule == 'LEAK_THREAD' and _daemoned(f, names):
            return True
    return False


def _daemoned(scope, names):
    """Whether `scope` sets a thread of `names` daemon."""
    return any(isinstance(n, ast.Assign) and any(isinstance(t, ast.Attribute) and t.attr == 'daemon'
                                                 and any(_is(t.value, m) for m in names) for t in n.targets)
               and not _no(n.value) for n in ast.walk(scope))


def _at_exit(target, rule, tree):
    """Whether the module `tree` ends what its holder `target` (`_FILE[0]`, a name of its own) is given in a function
    it registers with `atexit`."""
    told = {a.id for n in ast.walk(tree) if isinstance(n, ast.Call) and _dotted(n.func, {}) == 'atexit.register'
            for a in n.args[:1] if isinstance(a, ast.Name)}
    held = ast.unparse(target)
    return any(isinstance(f, ast.FunctionDef) and f.name in told and _ended(f.body, _aliases(f, held), rule)
               for f in tree.body)


def _caught(handler):
    """Whether an `except` catches every exception: bare, or BaseException."""
    return handler.type is None or 'BaseException' in ast.unparse(handler.type)


def _kept(target, rule, scope, cls, tree):
    """Whether what `target` is given is held in `scope` (a method of `cls`, or None) of the module `tree`."""
    if isinstance(target, ast.Attribute) and _is(target.value, 'self'):
        return _owned(target.attr, rule, cls)
    if isinstance(target, ast.Subscript) or isinstance(target, ast.Name) and isinstance(scope, ast.Module):
        return _at_exit(target, rule, tree) or isinstance(target, ast.Name) and _kept_in(target.id, rule, scope, cls, tree)
    return isinstance(target, ast.Name) and _kept_in(target.id, rule, scope, cls, tree)


def _ended_by(node, name, rule):
    """Whether the `try` `node` ends what `name` holds."""
    return _ended(node.finalbody, [name], rule, True) or _ended(node.body, [name], rule, True) and any(
        _caught(h) and _ended(h.body, [name], rule, True) for h in node.handlers)


def _stored(node, name, rule, scope, cls, tree):
    """Whether the assignment `node` keeps what `name` holds."""
    values = node.value.elts if isinstance(node.value, (ast.Tuple, ast.List)) else [node.value]
    return any(_is(v, name) and any(_kept(t, rule, scope, cls, tree) for t in _bound(node, v)
                                    if not isinstance(t, ast.Name)) for v in values)


def _added(node, of):
    """What `node` adds an argument `of` holds of to, or None."""
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in ('append', 'add'):
        return node.func.value if any(of(a) for a in node.args) else None
    return None


def _joined(scope, name, rule):
    """Whether `scope` ends `name`'s thread."""
    return _ended(scope.body, [name], rule) or _daemoned(scope, [name])


def _kept_in(name, rule, scope, cls, tree):
    """Whether what the name `name` holds is held in `scope`: a `with` item, returned, ended in a `finally` or in a
    catch-all that re-raises where the `try` ends it too, kept on `self` or by the module, or a thread joined."""
    for node in ast.walk(scope):
        if isinstance(node, ast.withitem) and any(_in(n, name) for n in ast.walk(node.context_expr)):
            return True
        if isinstance(node, (ast.Return, ast.Yield, ast.YieldFrom)) and node.value is not None and _in(node.value, name):
            return True
        if isinstance(node, ast.Try) and _ended_by(node, name, rule) or (
                isinstance(node, ast.Assign) and _stored(node, name, rule, scope, cls, tree)):
            return True
        to = _added(node, lambda a: _is(a, name))
        if to is not None and not _is(to, name):
            return _kept(to, rule, scope, cls, tree)
    return rule == 'LEAK_THREAD' and _joined(scope, name, rule)


def _apart(call, up):
    """Whether the process `call` starts is started apart from its starter, by design (DETACHED, SESSION)."""
    told = ' '.join(ast.unparse(k) for k in call.keywords)
    return bool(DETACHED.search(told)) or isinstance(up[call], ast.Expr) and bool(SESSION.search(told))


def _passing(node, at):
    """Whether `at` only hands `node` on."""
    if isinstance(at, ast.IfExp):
        return node is not at.test
    return isinstance(at, ast.Call) and node is not at.func and _dotted(at.func, {}).rpartition('.')[2] in PASSED


def _laid(node, at, up):
    """([the targets], True) the value `node`, in `at`, is laid in; (None, whether it is returned) of any other."""
    if isinstance(at, (ast.Tuple, ast.List)) and isinstance(up[at], (ast.Return, ast.Yield, ast.Assign)):
        return (_bound(up[at], node), True) if isinstance(up[at], ast.Assign) else (None, True)
    if isinstance(at, (ast.ListComp, ast.GeneratorExp)) and at.elt is node:
        node, at = at, up[at]
    return (_bound(at, node), True) if isinstance(at, (ast.Assign, ast.AnnAssign)) and at.value is node else (None, False)


def _left(call, rule, up):
    """Whether what `call` made may outlive it."""
    if rule == 'LEAK_THREAD':
        return any(k.arg == 'daemon' and not _no(k.value) for k in call.keywords)
    return rule == 'LEAK_PROC' and _apart(call, up)


def _held(call, rule, up, tree):
    """Whether what `call` made is held, by `rule`'s ways."""
    if _left(call, rule, up):
        return True
    node, at = call, up[call]
    while _passing(node, at):
        if isinstance(at, ast.Call) and _dotted(at.func, {}).rpartition('.')[2] in ('enter_context', 'push', 'callback'):
            return True
        node, at = at, up[at]
    if isinstance(at, (ast.withitem, ast.Return, ast.Yield, ast.YieldFrom)):
        return True
    if isinstance(at, ast.Attribute):
        return at.attr in ENDS[rule] and isinstance(up[at], ast.Call)
    scope, cls = _scope(at, up)
    targets, held = _laid(node, at, up)
    if held:
        return targets is None or any(_kept(t, rule, scope, cls, tree) for t in targets)
    if isinstance(at, (ast.ListComp, ast.GeneratorExp)) and at.elt is node:
        node, at = at, up[at]
    to = _added(at, lambda a: a is node)
    return to is not None and _kept(to, rule, scope, cls, tree)


def _kept_by(call, up):
    """The name what `call` made is kept by - its target's or attribute's, its key in a dict -, '' where none."""
    at, node = up[call], call
    if isinstance(at, ast.Dict) and node in at.values:
        key = at.keys[at.values.index(node)]
        return str(key.value) if isinstance(key, ast.Constant) else ''
    if isinstance(at, ast.Tuple) and isinstance(up[at], ast.Assign):
        target, place = up[at].targets[0], at.elts.index(node)
        at, node = up[at], (target.elts[place] if isinstance(target, ast.Tuple) and len(target.elts) > place else None)
        return getattr(node, 'attr', getattr(node, 'id', ''))
    if isinstance(at, (ast.Assign, ast.AnnAssign)):
        target = at.targets[0] if isinstance(at, ast.Assign) else at.target
        return getattr(target, 'attr', getattr(target, 'id', ''))
    return ''


def _queue_unbounded(node, up, path, names, allowed, detail):
    """What is said of a queue of a long-lived process with no bound, none where one is told."""
    kept = _kept_by(node, up) or _scope(node, up)[0].__dict__.get('name', '')
    if path.startswith(LONG) and _unbounded(node, names) and (path, kept) not in allowed:
        detail = '%s kept by %s has no bound: bound it, or say why not in UNBOUNDED' % (
            ast.unparse(node.func), kept or 'nothing')
    return detail


def scan_py(path, src, allowed=None):
    """The Python rules on `src`, the text of `path`: its hits, a queue `allowed` (UNBOUNDED unless told) none."""
    allowed = UNBOUNDED if allowed is None else allowed
    if not NAMED.search(src):
        return []
    try:
        tree = ast.parse(src, filename=path)
    except SyntaxError:
        return []
    up, hits = _up(tree), []
    names = _names(tree, up)
    for node in up:
        rule = _rule(node, names) if isinstance(node, ast.Call) else None
        detail = ''
        if rule == 'LEAK_QUEUE':
            detail = _queue_unbounded(node, up, path, names, allowed, detail)
        elif rule is not None and not _held(node, rule, up, tree):
            detail = ('%s(...) is let go: hold it by with, end it in a finally, return it or keep it on an object '
                      'that ends it' % ast.unparse(node.func))
        if detail:
            hits.append({'rule': rule, 'path': path, 'line': node.lineno, 'detail': detail})
    return hits


def _glue_hits(glue, hits, items):
    """The glue's hits, the files of it not staged read beside those that are."""
    for path in hot_static.listed(('host/tools/cores/',), ('.c', '.h')):
        if leak_glue.GLUE.match(path) and path not in glue:
            with open(os.path.join(REPO, path), encoding='utf-8', errors='replace') as handle:
                glue[path] = handle.read()
    known = leak_glue.glue(glue.values())
    hits += [h for p, t in items if leak_glue.GLUE.match(p) and p.endswith('.c') for h in leak_glue.scan(p, t, known)]
    return hits


def staged_hits(items):
    """The rules on `(path, text)` each, as staged - the glue's C read beside the tree's own: every hit, sorted."""
    items = list(items)
    glue = {p: t for p, t in items if leak_glue.GLUE.match(p)}
    hits = []
    if glue:
        hits = _glue_hits(glue, hits, items)
    hits += [h for p, t in items if p.endswith('.py') for h in scan_py(p, t)]
    return sorted(hits, key=lambda h: (h['path'], h['line'], h['rule']))


def past(hits):
    """(the hits past their file's row in APART - what stops a commit -, those within it)."""
    count = {}
    for h in hits:
        count[h['path'], h['rule']] = count.get((h['path'], h['rule']), 0) + 1
    over = [h for h in hits if count[h['path'], h['rule']] > APART.get(h['path'], {}).get(h['rule'], 0)]
    return over, [h for h in hits if h not in over]


def tree_hits():
    """(every hit of the tree as it stands - its tracked Python under host/ and the glue's C -, the texts read)."""
    items = []
    for path in hot_static.listed(('host/',), ('.py', '.c')):
        if path.endswith('.py') or leak_glue.GLUE.match(path):
            with open(os.path.join(REPO, path), encoding='utf-8', errors='replace') as handle:
                items.append((path, handle.read()))
    return staged_hits(items), len(items)


def main():
    hits, texts = tree_hits()
    over, apart = past(hits)
    for hit in over:
        print('[%s] %s:%d %s' % (hit['rule'], hit['path'], hit['line'], hit['detail']))
    print('leak-static: %d hits in %d texts, %d more held apart (APART)' % (len(over), texts, len(apart)))
    return 1 if over else 0


if __name__ == '__main__':
    sys.exit(main())
