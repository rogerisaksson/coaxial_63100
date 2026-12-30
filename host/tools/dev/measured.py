#!/usr/bin/env python3
"""No commit takes a function past an aerospace limit, nor lays an `if` inside an `if`.

    from tools.dev import measured
    hits = measured.staged_hits()                        # what the index worsens on HEAD: the pre-commit's
    hits = measured.between('ORIG_HEAD', 'HEAD')         # what a pull or a rebase brought in: incoming.py's
    python -X utf8 host/tools/dev/measured.py            # what stands past each limit, by folder
    python -X utf8 host/tools/dev/measured.py --path P   # ... each function of it in the files P names

Own C and Python, function by function, and the Lisp texts' defining forms by their paths and levels; the tests, the
headers, the papers' texts and the pages of rows by their branches alone, FN_NESTED and FN_MOVES (docs/MISRA.md says
where each limit is from):

- FN_PATHS: a Python function's cyclomatic complexity - the decisions that fork its path and one - past PATHS; C's are
  misra_rows' p10.cc.
- FN_DEPTH: control statements inside one another past DEPTH.
- FN_NESTED: an `if` in a branch of another, whatever loops stand between; an `else if` or an `elif` is on its `if`'s own
  level, an inner function apart. The ways out: return or `continue` at once, join the two conditions, pick the value
  (`?:`, a mask), or lay the states and their moves in a machine (a `switch`, a table), whose moves a log can tell.
- FN_MOVES: the moves of a state kept from call to call, or from turn to turn of a loop, that a function's branches both
  ask and set by a constant, past MOVES: a state machine nobody has written down (tools/dev/moves.py). The ways out: the
  next state reckoned in one place (`state = a if held else b`), a machine told as one (a `switch`, a `match`, a table of
  its moves), or no state at all where what is there says it.
- FN_LINES: a Python function past power10.PAGE lines, its docstring aside; C's are misra_rows' p10.4.
- FN_PARAMS: parameters given by their place past PARAMS: one a Python call must name (after `*`) tells itself. A kernel's
  are not counted: its arrays come a `restrict` pointer each, as it vectorises; nor are those of a Python function the
  tracer makes such a kernel of (`tools.cores.bodied`, `held`): the C is called as the function is, by place.
- FN_LOOP: a branch inside a kernel's innermost loop (KERNELS) - one that calls no function of its file that loops -, what
  keeps a loop scalar: told where one is added. Those that stand are early ways out, sifts and packings, or loops gcc
  turns branch-free itself (docs/MISRA.md).
- FN_AOS: a member of an indexed element read in a kernel's loop (`x[i].m`): an array of structs, where a structure of
  arrays - each field a flat array of its own - keeps the loop's lanes full and its cache lines whole. A constant's
  table, named in capitals, is none: its rows are read whole, in table order.

A function that stands past a limit may stay there, not go further; a new one is held to the limit. What a file holds
past a limit in all is what may not grow: a function split, or one moved under its own name, is no growth. Where a split
would cost time, the line its body opens on, or the one above, says `measured(<rule>): <what was timed>`, and the rule
lets it be.
"""
import argparse
import ast
import collections
import os
import re
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import blobs, hot_numpy, misra, moves, power10, token_budget
from tools.dev.module_names import module

#: NASA NPR 7150.2D SWE-220's complexity, HIS's nesting level and JSF AV rule 110's parameters, each the most; and the
#: moves of a state a function may lay in its branches: one, a latch.
PATHS, DEPTH, PARAMS, MOVES = 15, 4, 7, 1
#: The C that runs in a pass or a sample, array work alone: the cores and the filters, not the wire's and the board's.
KERNELS = re.compile(r'^(wbc|se3|aero|mppi|ctrl|drive|filter|thermal)/src/|^host/tools/cores/(raster|sound|vision|way|identify|mppi)\w*\.c$')
#: What opens a level in a C function, what a loop is, and what branches inside one.
CONTROL = re.compile(r'\b(?:if|else|for|while|do|switch)\b')
LOOPS, BRANCHES = re.compile(r'\b(?:for|while|do)\b'), re.compile(r'\b(?:if|switch|goto|continue|break|return)\b|&&|\|\|')
#: An indexed element's member, the array's name before its index: an array of structs read.
ELEMENT = re.compile(r'\b(\w+)\s*\[[^\[\]]*(?:\[[^\[\]]*\][^\[\]]*)*\]\s*(?:\.|->)\s*[A-Za-z_]')
DIRECTIVE = re.compile(r'^[ \t]*#(?:[^\n\\]|\\.|\\\n)*', re.M)
#: What a tool lays a table in, and how a function says what its split cost.
TABLE, WAIVED = '_rows.py', re.compile(r'measured\((FN_\w+)\):\s*\S')
DEFS = (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)
#: A Lisp text's words: a comment, a string, a parenthesis or an atom. The forms that fork a path, those that open a
#: level, and those whose clauses fork it each, from which element on.
LISP = re.compile(r';[^\n]*|#\|.*?\|#|"(?:\\.|[^"\\])*"|[()]|[^\s()";]+', re.S)
LISP_FORKS = frozenset({'if', 'when', 'unless', 'and', 'or', 'dolist', 'dotimes', 'loop', 'do'})
LISP_LEVELS = LISP_FORKS - {'and', 'or'} | {'cond', 'case', 'ecase'}
CLAUSES_FROM = {'cond': 1, 'case': 2, 'ecase': 2}
LISP_CLAUSED = frozenset(CLAUSES_FROM)
#: Python's forks, and what opens a level in it.
PY_FORKS = (ast.If, ast.IfExp, ast.For, ast.AsyncFor, ast.While, ast.ExceptHandler, ast.comprehension, ast.match_case)
PY_LEVELS = (ast.If, ast.For, ast.AsyncFor, ast.While, ast.Try, ast.With, ast.AsyncWith, ast.Match)
#: What opens a branch in C.
C_BRANCHES = ('if', 'else')


def owned(path):
    """Whether `path` is read: own C, its headers too, Python and Lisp."""
    if path.endswith(('.py', '.lisp')):
        return path.startswith('host/')
    return misra.own(path)


def _aside(path):
    """Whether `path` is held by its branches alone (BRANCHED): a test, a header, a paper's, a page of rows."""
    return path.endswith(('.h', TABLE)) or any(folder in path for folder in ASIDE)


def _blocks(body):
    """[(what opens it, where, its end, its depth)] of each control block of a C function's `body`, braces and all."""
    stack, out, last = [], [], 0
    for at, ch in enumerate(body):
        if ch == '{':
            word = CONTROL.search(body[last:at])
            stack.append((word.group(0) if word else '', at, sum(1 for w, *_ in stack if w) + bool(word)))
            last = at + 1
        elif ch == '}' and stack:
            word, begun, depth = stack.pop()
            out += [(word, begun, at, depth)] if word else []
            last = at + 1
        elif ch == ';' and body.count('(', last, at) == body.count(')', last, at):
            last = at + 1
    return out


def _looping(bodies):
    """What tells a call of a function of `bodies` {name: body} that loops, itself or through one it calls; None for none."""
    found = {name for name, body in bodies.items() if any(LOOPS.fullmatch(b[0]) for b in _blocks(body))}
    while found:
        told = re.compile(r'\b(?:%s)\s*\(' % '|'.join(sorted(found)))
        more = {name for name, body in bodies.items() if name not in found and told.search(body)}
        if not more:
            return told
        found |= more
    return None


def _branching(body, blocks, looping):
    """The branches in the innermost loops of `body`, by its `blocks`: in those that hold no loop and call none that loops
    (`looping`)."""
    loops = [b for b in blocks if LOOPS.fullmatch(b[0])]
    inner = [body[b[1]:b[2]] for b in loops if not any(b[1] < c[1] and c[2] < b[2] for c in loops)]
    return sum(len(BRANCHES.findall(text)) for text in inner if not (looping and looping.search(text)))


def _parameters(head):
    """How many parameters a C function's `head` names."""
    params = head[head.index('(') + 1:head.rindex(')')] if '(' in head else ''
    level, commas = 0, 0
    for ch in params:
        level += (ch in '([') - (ch in ')]')
        commas += ch == ',' and level == 0
    return 0 if params.strip() in ('', 'void') else commas + 1


def _walked(body, blocks):
    """The members of indexed elements read in the outermost loops of `body`, by its `blocks`: a constant's table's none."""
    loops = [b for b in blocks if LOOPS.fullmatch(b[0])]
    outer = [body[b[1]:b[2]] for b in loops if not any(c[1] < b[1] and b[2] < c[2] for c in loops)]
    return sum(not name.isupper() for text in outer for name in ELEMENT.findall(text))


def _ifs_inside(blocks):
    """How many of a C function's `blocks` open an `if` in a branch of another."""
    branches = [b for b in blocks if b[0] in C_BRANCHES]
    return sum(any(b[1] < begun and end < b[2] for b in branches) for word, begun, end, _depth in blocks if word == 'if')


def of_c(path, text):
    """[name, line, {rule: how much}] of each function of `path`'s C `text`."""
    functions = [(*row[:4], DIRECTIVE.sub('', row[4])) for row in power10.functions(text)]
    kernel = KERNELS.match(path)
    looping, out = _looping({row[0]: row[4] for row in functions}) if kernel else None, []
    for name, first, _last, head, body in functions:
        blocks = _blocks(body)
        past = ({'FN_LOOP': _branching(body, blocks, looping), 'FN_AOS': _walked(body, blocks)} if kernel
                else {'FN_PARAMS': _parameters(head)})
        out.append([name, first, dict(past, FN_DEPTH=max([b[3] for b in blocks], default=0), FN_NESTED=_ifs_inside(blocks),
                                      FN_MOVES=moves.in_c(head, body, blocks))])
    return out


def _inside(node):
    """The nodes of a function's own body, its inner functions' bodies left out."""
    left = list(node.body)
    while left:
        one = left.pop()
        if not isinstance(one, DEFS + (ast.ClassDef,)):
            yield one
            left += list(ast.iter_child_nodes(one))


def _depth(body, level=0):
    """How deep control statements stand in one another under `body`; an `elif` on its `if`'s own level."""
    deepest = level
    for node in body:
        if isinstance(node, DEFS + (ast.ClassDef,)):
            continue
        opens = isinstance(node, PY_LEVELS)
        for part in moves.PARTS:
            under = getattr(node, part, [])
            chained = part == 'orelse' and isinstance(node, ast.If) and len(under) == 1 and isinstance(under[0], ast.If)
            deepest = max(deepest, _depth(under, level + (opens and not chained))) if under else deepest
        deepest = max(deepest, level + opens)
    return deepest


def _branches(node):
    """The bodies of the `if` `node` and its `elif`s, the last `else`'s with them: one level, all of them."""
    out = [node.body]
    while len(node.orelse) == 1 and isinstance(node.orelse[0], ast.If) and node.orelse[0].col_offset == node.col_offset:
        node = node.orelse[0]
        out.append(node.body)
    return out + [node.orelse]


def _nested(body, within=False):
    """How many `if`s under `body` stand in a branch of another; `within` whether `body` does already."""
    count = 0
    for node in body:
        if isinstance(node, DEFS + (ast.ClassDef,)):
            continue
        forks = isinstance(node, ast.If)
        under = _branches(node) if forks else [getattr(node, part, []) for part in moves.PARTS]
        count += (forks and within) + sum(_nested(part, within or forks) for part in under)
    return count


def _forks(nodes):
    """What forks the path through a function's own `nodes`."""
    return (sum(isinstance(n, PY_FORKS) for n in nodes) + sum(len(n.values) - 1 for n in nodes if isinstance(n, ast.BoolOp))
            + sum(len(n.ifs) for n in nodes if isinstance(n, ast.comprehension)))


def _of_function(node):
    """{rule: how much} of the Python function `node`, its docstring's lines left out."""
    args = node.args.posonlyargs + node.args.args
    said = node.body[0] if ast.get_docstring(node) is not None else None
    told = (said.end_lineno or said.lineno) - said.lineno + 1 if said else 0
    return {'FN_PATHS': 1 + _forks(list(_inside(node))), 'FN_DEPTH': _depth(node.body), 'FN_NESTED': _nested(node.body),
            'FN_MOVES': moves.in_python(node),
            'FN_LINES': (node.end_lineno or node.lineno) - node.lineno + 1 - told,
            'FN_PARAMS': len(args) - (bool(args) and args[0].arg in ('self', 'cls'))}


def of_python(text):
    """[name, line, {rule: how much}] of each function of a Python `text`, an inner one its own, a lambda none."""
    out, left = [], [('', ast.parse(text))]
    while left:
        name, node = left.pop()
        for child in ast.iter_child_nodes(node):
            opens = isinstance(child, DEFS[:2] + (ast.ClassDef,))
            inner = '.'.join(filter(None, (name, child.name))) if opens else name
            if isinstance(child, DEFS[:2]):
                out.append([inner, child.lineno, _of_function(child)])
            left.append((inner, child))
    return sorted(out, key=lambda row: row[1])


def _form_opened(stack, row, line):
    """A form opened: its place in the one round it counted, a row begun where it is the outermost."""
    if stack:
        head, _level, seen = stack[-1]
        stack[-1][0], stack[-1][2] = head or '(', seen + 1
        row[2]['FN_PATHS'] += head in LISP_CLAUSED and seen >= CLAUSES_FROM[head]
    else:
        row = ['', line, {'FN_PATHS': 1, 'FN_DEPTH': 0}]
    stack.append(['', stack[-1][1] if stack else 0, 0])
    return row


def of_lisp(text):
    """[name, line, {rule: how much}] of each form a Lisp `text` defines at its top (its head opens on `def`): its paths
    and its levels, comments and strings aside."""
    out, line, at = [], 1, 0
    stack: list[list[Any]] = []
    row: list[Any] = ['', 0, {}]
    for m in LISP.finditer(text):
        line, at, word = line + text.count('\n', at, m.start()), m.start(), m.group(0)
        if word == '(':
            row = _form_opened(stack, row, line)
        elif word == ')':
            out += [row] if len(stack) == 1 and row[0] else []
            stack = stack[:-1]
        elif stack and word[0] not in ';"' and not word.startswith('#|'):
            _lisp_word(stack, row, word.lower())
    return out


def _lisp_word(stack, row, word):
    """An atom `word` read into its list, the last of `stack` [head, level, elements]: a head told, a defined name kept."""
    head, level, seen = stack[-1]
    stack[-1][2] = seen + 1
    if len(stack) == 1 and seen == 1 and head.startswith('def') and head != 'defpackage':
        row[0] = word
    if not head:
        stack[-1][0] = word
        row[2]['FN_PATHS'] += word in LISP_FORKS
        stack[-1][1] = level + (word in LISP_LEVELS)
        row[2]['FN_DEPTH'] = max(row[2]['FN_DEPTH'], stack[-1][1])


#: Each rule's limit: what a function may hold of it.
LIMITS = {'FN_PATHS': PATHS, 'FN_DEPTH': DEPTH, 'FN_NESTED': 0, 'FN_MOVES': MOVES, 'FN_LINES': power10.PAGE, 'FN_PARAMS': PARAMS, 'FN_LOOP': 0,
          'FN_AOS': 0}
#: What a test, a header, a paper's text and a page of rows are held to, and the folders of the first and the third.
BRANCHED, ASIDE = frozenset({'FN_NESTED', 'FN_MOVES'}), ('/tests/', '/test/', '/notebook')


def read(path, text):
    """[name, line, {rule: how much}] of `path`'s functions past a limit it is held to, those waived at their line left out."""
    if token_budget.GENERATED in text.split('\n', 1)[0]:
        return []
    try:
        told = of_python(text) if path.endswith('.py') else of_lisp(text) if path.endswith('.lisp') else of_c(path, text)
    except SyntaxError:                                                     # magic_static tells a text that is no Python
        return []
    lines, out, held = text.splitlines(), [], BRANCHED if _aside(path) else frozenset(LIMITS)
    for name, line, got in told:
        waived = set(WAIVED.findall('\n'.join(lines[max(0, line - 2):line])))
        past = {rule: n for rule, n in got.items() if n > LIMITS[rule] and rule in held - waived}
        if past:
            out.append([name, line, past])
    return out


def grown(now, before):
    """The hits of `now` {path: `read`} over `before`, its parents': in each file that holds more past a limit than it
    did, the functions past it that stood nowhere, by their path and name or by their last name alone, as far past it."""
    rows = [row for tree in before for row in _rows(tree)]
    stood = _most([((path, name, rule), n) for path, name, _line, rule, n in rows]
                  + [((name.rsplit('.', 1)[-1], rule), n) for _path, name, _line, rule, n in rows])
    held = _most([row for tree in before for row in _excess(tree).items()])
    grew = {key for key, n in _excess(now).items() if n > held[key]}
    hits = []
    for path, name, line, rule, n in _rows(now):
        was = stood[path, name, rule] or stood[name.rsplit('.', 1)[-1], rule]
        if (path, rule) in grew and n > was:
            hits.append({'rule': rule, 'path': path, 'line': line, 'detail': '%s: %d, the most %d%s' % (
                name, n, LIMITS[rule], ', %d before' % was if was else '')})
    return sorted(hits, key=lambda h: (h['path'], h['line'], h['rule']))


def _rows(tree):
    """(path, name, line, rule, how much) of each function of `tree` {path: `read`} past a limit."""
    return [(path, name, line, rule, n) for path, rows in tree.items() for name, line, past in rows
            for rule, n in past.items()]


def _most(pairs):
    """{key: the most it is given} of `pairs`, 0 where it is given none."""
    out = collections.Counter()
    for key, n in pairs:
        out[key] = max(out[key], n)
    return out


def _excess(tree):
    """{(path, rule): what its functions hold past the limit, in all}."""
    out = collections.Counter()
    for path, _name, _line, rule, n in _rows(tree):
        out[path, rule] += n - LIMITS[rule]
    return out


def _placed(tree, traced):
    """`tree` {path: `read`} without the parameters of each function the tracer is given (`traced`, their dotted names)."""
    out = {}
    for path, rows in tree.items():
        kept = [(name, line, {rule: n for rule, n in past.items()
                              if rule != 'FN_PARAMS' or not path.endswith('.py') or '%s.%s' % (module(path), name) not in traced})
                for name, line, past in rows]
        out[path] = [row for row in kept if row[2]]
    return out


def _read(refs):
    trees = [{p: b for p, b in blobs.listed(ref, ('.py', '.c', '.lisp'), '.').items() if owned(p)} for ref in refs]
    return [_placed(tree, traced) for tree, traced in zip(
        blobs.read('measured', [__file__, moves.__file__, power10.__file__], read, trees), hot_numpy.traced(refs))]


def staged_hits():
    """What the index worsens on the commit it will stand on, or on both a merge joins."""
    now, *before = _read([None] + blobs.parents())
    return grown(now, before)


def between(a, b):
    """What the way from commit `a` to commit `b` worsened."""
    was, now = _read([a, b])
    return grown(now, [was])


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--path', action='append', default=[], help='each function of the files whose path holds this')
    args = p.parse_args(argv)
    by, worst = collections.defaultdict(collections.Counter), collections.defaultdict(list)
    for path, rows in sorted(_read([None])[0].items()):
        for name, line, past in rows:
            for rule, n in past.items():
                by[rule]['/'.join(path.split('/')[:3 if path.startswith('host/') else 2])] += 1
                worst[rule].append((n, '%s:%d %s' % (path, line, name)))
                if any(q in path for q in args.path):
                    print('%s:%d [%s] %s: %d, the most %d' % (path, line, rule, name, n, LIMITS[rule]))
    for rule, folders in sorted(by.items()):
        print('%6d %s past %d: %s; the most %s' % (
            sum(folders.values()), rule, LIMITS[rule], ', '.join('%s %d' % f for f in folders.most_common(6)),
            '%d in %s' % max(worst[rule])))
    return 0


if __name__ == '__main__':
    sys.exit(main())
