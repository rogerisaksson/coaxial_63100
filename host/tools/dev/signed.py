#!/usr/bin/env python3
"""No text and no commit says who made it: no trailer, author's line, company or copyright.

    python -X utf8 host/tools/dev/signed.py                 # every such line in the tree, file:line
    python -X utf8 host/tools/dev/signed.py origin/main     # and in the messages of the commits since that one

What stood in the agent's text alone, broken in 76 commits of the 2 012 made under it (docs/findings/agent_text.md): the
pre-commit holds the texts (tools/dev/commit_rules.py), the pre-push the messages (tools/dev/incoming.py).
"""
import re
import subprocess
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import named

#: A trailer, an author's tag or a copyright, at a line's start behind its comment's marks.
SIGNED = re.compile(r'^[\s#;/*"\'<!-]*((?:co-authored|signed-off|reviewed|generated)-by\s*:|@author\b|author\s*:|copyright\b.*\d{4}'
                    r'|\(c\)\s*\d{4}|all rights reserved)', re.I | re.M)
#: What tells of other people's work, by its own terms.
OTHERS = ('LICENSE', 'docs/papers/', 'host/tests/takes/')


def lines(text):
    """[(line, what it says)] of `text` that say who made it."""
    return [(text.count('\n', 0, m.start(1)) + 1, m.group(1)[:60]) for m in SIGNED.finditer(text)]


def finds(items):
    """[(path, line, what it says)] of the (path, text) given, others' own work and generated files passed by."""
    return [(path, *row) for path, text in items if path.endswith(named.READ) and not path.startswith(named.SKIPPED + OTHERS)
            for row in lines(text)]


def messages(had, has='HEAD'):
    """[(commit, line, what it says)] of the messages of the commits from `had` to `has`."""
    told = subprocess.run(('git', '-C', REPO, 'log', '--format=%h%x00%B%x01', '%s..%s' % (had, has)), capture_output=True,
                          text=True, encoding='utf-8', errors='replace').stdout
    return [(name.strip(), *row) for name, _nul, body in (part.partition('\0') for part in told.split('\x01'))
            for row in lines(body)]


def main(argv):
    """Print each line that says who made it; 1 on any."""
    found = finds(sorted(named.read().items())) + (messages(argv[0]) if argv else [])
    for where, line, said in found:
        print('%s:%d: %s' % (where, line, said))
    print('%d lines say who made them' % len(found))
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
