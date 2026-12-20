#!/usr/bin/env python3
"""Whether a Python file means what it did, its constants named and its comments written since.

    python -X utf8 host/tools/dev/same_meaning.py                     # each Python file that differs from HEAD
    python -X utf8 host/tools/dev/same_meaning.py --base REF --path P  # ... from REF, those whose path holds P
    faults = same_meaning.apart(before, after)                        # [] where two texts are the same

Both texts are parsed, their docstrings dropped, and each name a module binds once to a plain value - a number, a string,
a tuple of them, an expression of such names - put back where it is used. What is then left must be the same tree: each
function's, each class's, the module's own statements. A number named, moved into a table of plain values or said to be
known passes; one changed, a function split or an argument moved is told by its place.
"""
import argparse
import ast
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO

DEFS = (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)
#: What a plain value is made of.
PLAIN = (ast.Constant, ast.Tuple, ast.UnaryOp, ast.BinOp, ast.Name, ast.operator, ast.unaryop, ast.expr_context)


def _plain(node):
    return all(isinstance(n, PLAIN) for n in ast.walk(node))


def _pairs(statement):
    """[(a name, its value)] of `A = 1` or `A, B = 1, 2`, [] of any other statement or where a value is not plain."""
    if not (isinstance(statement, ast.Assign) and len(statement.targets) == 1 and _plain(statement.value)):
        return []
    target, value = statement.targets[0], statement.value
    pairs: list[tuple[ast.expr, ast.expr]] = [(target, value)]
    if isinstance(target, ast.Tuple) and isinstance(value, ast.Tuple) and len(target.elts) == len(value.elts):
        pairs = list(zip(target.elts, value.elts))
    named = [(t.id, v) for t, v in pairs if isinstance(t, ast.Name)]
    return named if len(named) == len(pairs) else []


class _Put(ast.NodeTransformer):

    """Each name of `held` put back by its value."""

    def __init__(self, held):
        self.held = held

    def visit_Name(self, node):                                                                                # noqa: N802
        value = self.held.get(node.id) if isinstance(node.ctx, ast.Load) else None
        return self.visit(value) if value is not None else node


def _stripped(tree):
    """`tree` with its docstrings dropped."""
    for node in ast.walk(tree):
        body = getattr(node, 'body', None)
        if isinstance(node, DEFS + (ast.Module,)) and body and isinstance(body[0], ast.Expr) and isinstance(
                body[0].value, ast.Constant) and isinstance(body[0].value.value, str):
            node.body = body[1:] or [ast.Pass()]
    return tree


def _meant(text):
    """{a definition's name, or '' and its place: what it means} of a module's `text`."""
    tree, held = _stripped(ast.parse(text)), {}
    bound = [n.id for n in ast.walk(tree) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)]
    for statement in tree.body:
        held.update({name: value for name, value in _pairs(statement) if bound.count(name) == 1})
    put, out, rest = _Put(held), {}, 0
    for statement in tree.body:
        if _pairs(statement) and all(name in held for name, _value in _pairs(statement)):
            continue
        told = ast.dump(put.visit(ast.parse(ast.unparse(statement)).body[0]))
        if isinstance(statement, DEFS):
            out[statement.name] = told
        else:
            rest += 1
            out['statement %d' % rest] = told
    return out


def apart(before, after):
    """What `after` means otherwise than `before`, a definition each; a plain constant gone or new is none."""
    was, now = _meant(before), _meant(after)
    return sorted({name for name in {**was, **now} if was.get(name) != now.get(name)})


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--base', default='HEAD')
    p.add_argument('--path', action='append', default=[])
    args = p.parse_args(argv)
    git = ['git', '-C', REPO]
    changed = subprocess.run(git + ['diff', '--name-only', '--diff-filter=M', args.base, '--', '*.py'], capture_output=True,
                             text=True, encoding='utf-8').stdout.split()
    faults = 0
    for path in [p for p in changed if not args.path or any(q in p for q in args.path)]:
        was = subprocess.run(git + ['show', '%s:%s' % (args.base, path)], capture_output=True, text=True,
                             encoding='utf-8').stdout
        with open(os.path.join(REPO, path), encoding='utf-8') as f:
            told = apart(was, f.read())
        faults += bool(told)
        print('%s: %s' % (path, 'another meaning: ' + ', '.join(told[:12]) if told else 'the same'))
    return 1 if faults else 0


if __name__ == '__main__':
    sys.exit(main())
