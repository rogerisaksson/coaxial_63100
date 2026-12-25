#!/usr/bin/env python3
"""The code a pull or a rebase brought in, held to the rules a commit is: told, where git goes on.

    python -X utf8 -m tools.dev.incoming            # from host/: what ORIG_HEAD..HEAD changed - .githooks/post-merge's
    python -X utf8 -m tools.dev.incoming A B        # what changed from commit A to commit B
    python -X utf8 -m tools.dev.incoming checkout   # a commit checked out (post-checkout): no code came in, nothing

A commit of one's own is stopped by the pre-commit on a wait with no end or a fork (tools/dev/hang_static.py), on a
broken hot-loop rule (tools/dev/hot_static.py), on a file past what a model reads whole or a brief past its line
(tools/dev/commit_rules.py: two sides each within the budget made one past it, and CI's every job told it), on numpy the interpreter runs in a loop (tools/dev/hot_numpy.py),
on a value no definition states (tools/dev/magic_static.py), on a function past an aerospace limit
(tools/dev/measured.py), on a name its module no longer holds (tools/dev/module_names.py) and on a leak
(tools/dev/leak_static.py). Code written elsewhere
reaches a tree unseen by that hook - a pull's, a rebase's upstream. So each Python and C file such a step changed is
read as the tree now holds it and held to the same rules here; what they find is told with its place. Nothing is
stopped: the hooks that follow a merge and a rebase come after the fact, and the next commit of that file is where
its fault is held.
"""
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import (
    commit_rules, hang_static, hot_numpy, hot_static, leak_static, magic_static, measured, module_names, signed, token_budget,
)

#: The texts the rules read; the faults told at most, the rest counted.
READ, TOLD = ('.py', '.c', '.h'), 30
#: The rules that judge what one commit adds to another.
NETTED = (hot_numpy, magic_static, measured, module_names)


def changed(a='ORIG_HEAD', b='HEAD', ends=READ):
    """The paths of `ends` - Python's and C's - that differ from commit `a` to commit `b` and stand at `b`: what the
    step from one to the other brought in. [] where either is no commit - a tree that never pulled."""
    done = subprocess.run(['git', 'diff', '--name-only', '--diff-filter=ACMR', a, b], cwd=REPO, capture_output=True,
                          text=True, encoding='utf-8', errors='replace')
    return [] if done.returncode else [p for p in done.stdout.splitlines() if p.endswith(ends)]


def judged(items):
    """The pre-commit's text rules on `(path, text)` each: the waits with no end, the hot loop's, then the leaks
    past their files' rows (`leak_static.past`)."""
    items = list(items)
    return hang_static.staged_hits(items) + hot_static.staged_hits(items) + leak_static.past(
        leak_static.staged_hits(items))[0]


def _read(paths):
    """(path, text) of each of `paths` that stands in the tree."""
    for path in paths:
        try:
            with open(os.path.join(REPO, path), encoding='utf-8', errors='replace') as handle:
                yield path, handle.read()
        except OSError:
            continue


def said(paths):
    """1 where one of `paths` is written as the pre-commit lets none be, or is past the token budget: told."""
    return commit_rules.texts([(path, len(text) / 4.0, text) for path, text in _read(paths)
                               if token_budget.read(path, text)], commit_rules.SAID)


def hits(paths):
    """Every fault of the tree's `paths` as they stand: the text rules', and a core's vectorised loop lost where
    this host builds them (a source that does not build is told as one)."""
    items = list(_read(paths))
    found = judged(items)
    try:
        found += hot_static.simd([path for path, _text in items])
    except (OSError, RuntimeError) as error:
        found.append({'rule': 'HOT_SIMD', 'path': 'a core', 'line': 0, 'detail': str(error).strip()[-200:]})
    return found


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    if args[:1] == ['checkout']:
        return 0
    had, has = args[:2] if len(args) >= 2 else ('ORIG_HEAD', 'HEAD')
    paths, worded = changed(had, has), said(changed(had, has, token_budget.EXTENSIONS))
    worded |= commit_rules.listed('a message that says who made its commit - say it without (tools/dev/signed.py)',
                                  ['%s:%d %s' % row for row in signed.messages(had, has)])
    found = hits(paths)
    for rule in NETTED if paths else ():
        found += rule.between(had, has)
    for hit in found[:TOLD]:
        print('  [%s] %s:%d %s' % (hit['rule'], hit['path'], hit['line'], hit['detail']))
    if found:
        print("incoming: %d fault%s in the %d files brought in - a wait with no end, a fork, a hot-loop rule broken, "
              "numpy in a loop, a value no definition states, a function past a limit, a name its module no longer holds or "
              "a leak (tools/dev/hang_static.py, hot_static.py, hot_numpy.py, magic_static.py, measured.py, "
              "module_names.py, leak_static.py); the pre-commit holds each at its next commit"
              % (len(found), '' if len(found) == 1 else 's', len(paths)))
    elif paths:
        print("incoming: the %d files brought in stand under the pre-commit's rules" % len(paths))
    return 1 if found or worded else 0


if __name__ == '__main__':
    sys.exit(main())
