"""The tree's text held to no dates; a protocol's version named by one is its name (test_layout)."""
import io
import os
import re

from tools.dev import github

#: Two protocols name their versions by a date: MCP's, and GitHub's REST API's (`tools.dev.github`). Names, no dates.
VERSIONS = ('2024-11-05', github.VERSION)
DATE = re.compile(
    r'\b202\d-[01]\d-[0-3]\d\b'
    r'|\b(?:Jan|Feb|Mar|Apr|May|Jun|Jul|Aug|Sep|Oct|Nov|Dec)[a-z]*\s+\d{1,2},?\s+202\d\b'
    r'|\b\d{1,2}\s+(?:Jan|Feb|Mar|Apr|May|Jun|Jul|Aug|Sep|Oct|Nov|Dec)[a-z]*\s+202\d\b')
TEXT_EXT = ('.py', '.c', '.h', '.md', '.ps1', '.yaml')
SKIP_DIRS = {'.git', 'build', 'drivers', 'middlewares', '.venv', '__pycache__', '.pytest_cache'}


def dated(repo):
    """['path (its first date)'] of the text files under `repo` that hold a date."""
    out = []
    for here, dirs, names in os.walk(repo):
        dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS and not d.startswith('.'))
        for name in sorted(names):
            if not name.endswith(TEXT_EXT):
                continue
            path = os.path.join(here, name)
            with io.open(path, encoding='utf-8', errors='replace') as fh:
                hits = [m for m in DATE.findall(fh.read()) if m not in VERSIONS]
            if hits:
                out.append('%s (%s)' % (os.path.relpath(path, repo).replace(os.sep, '/'), hits[0]))
    return out
