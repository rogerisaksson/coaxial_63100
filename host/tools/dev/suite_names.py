#!/usr/bin/env python3
"""Every suite's name laid as a constant in suites_named.py: the one place a suite file is spelt.

    python -X utf8 tools/dev/suite_names.py --write     # lay tools/dev/suites_named.py of host/tests/test_*.py
    python -X utf8 tools/dev/suite_names.py --check     # 1 where suites_named.py is not what --write lays
    suite_names.finds(items)                            # (path, line, literal) each bare suite name: the pre-commit's
    suite_names.stale()                                 # whether suites_named.py is other than --write lays it

A suite is named by its file's stem past test_, upper case: test_views_flying.py is VIEWS_FLYING. Every module of
host/ outside host/tests/ reads a suite's name of suites_named, so a name no suite has fails at its import; a bare
'test_x.py' there is a second spelling free to drift, and the pre-commit stops the commit that adds one (`finds`).
"""
import argparse
import ast
import glob
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST
from tools.dev.module_names import UNDER
from tools.dev.named import generated

#: The file laid, and the suites' folder it is laid of.
PATH = os.path.join(HOST, 'tools', 'dev', 'suites_named.py')
TESTS = os.path.join(HOST, 'tests')
#: A suite's file name, whole: what a bare literal of one is.
SUITE = re.compile(r'test_\w+\.py')
#: The texts the rule reads: host's Python but its tests and the table itself.
APART = ('host/tests/', 'host/tools/dev/suites_named.py')
NOTICE = "The suites' names: written by host/tools/dev/suite_names.py, not by hand."
#: The staged paths that can leave the table stale: a suite, the table, this file.
LAYS = ('host/tests/test_', 'host/tools/dev/suites_named.py', 'host/tools/dev/suite_names.py')


def name(suite):
    """The constant `suite`, a test file's name, is read by: its stem past test_, upper case."""
    return suite[len('test_'):-len('.py')].upper()


def suites():
    """The suite files of host/tests/, sorted."""
    return sorted(os.path.basename(p) for p in glob.glob(os.path.join(TESTS, 'test_*.py')))


def text(files):
    """suites_named.py's text of `files`: a constant a suite."""
    return '"""%s"""\n\n%s' % (NOTICE, ''.join("%s = '%s'\n" % (name(f), f) for f in files))


def stale(path=PATH):
    """Whether the table at `path`, suites_named.py's own unless told, is other than --write lays it now."""
    try:
        with open(path, encoding='utf-8', newline='') as f:
            return f.read() != text(suites())
    except OSError:
        return True


def _bare(text_):
    """[(line, literal)] of each string in `text_` that is a suite's file name whole."""
    try:
        tree = ast.parse(text_)
    except (SyntaxError, ValueError):
        return []
    return [(node.lineno, node.value) for node in ast.walk(tree)
            if isinstance(node, ast.Constant) and isinstance(node.value, str) and SUITE.fullmatch(node.value)]


def finds(items):
    """[(path, line, literal)] of each bare suite name the (path, text) given - a commit's staged texts - spell: host's
    Python outside its tests and suites_named.py, generated files passed by."""
    return [(path, line, literal) for path, text_ in sorted(items)
            if path.startswith(UNDER) and path.endswith('.py') and not path.startswith(APART) and not generated(text_)
            for line, literal in _bare(text_)]


def main(argv=None):
    """Lay suites_named.py (--write), or say whether it is stale (--check, 1 where it is)."""
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--write', action='store_true', help='lay tools/dev/suites_named.py anew')
    p.add_argument('--check', action='store_true', help='1 where tools/dev/suites_named.py is not what --write lays')
    args = p.parse_args(argv)
    if args.write:
        with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text(suites()))
    old = stale()
    print('suite_names: %d suites, suites_named.py %s' % (len(suites()), 'stale (--write)' if old else 'laid'))
    return 1 if args.check and old else 0


if __name__ == '__main__':
    sys.exit(main())
