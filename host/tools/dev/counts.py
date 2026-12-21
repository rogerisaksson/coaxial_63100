"""How many checks each suite and each test group last reported."""
import io
import json
import os

from tools.cores.compiler import GCOV_VAR
from tools.dev.suites import ROOT

#: Whether this run is instrumented - its C under gcov, its Python under coverage.py (tools/dev/cover.py) -: its
#: seconds a plain run's many times over (test_wasd 409 s, 16729 s so), its record kept apart and planned by alone.
INSTRUMENTED = bool(os.environ.get(GCOV_VAR))
PATH = ROOT / 'tests' / ('.counts.gcov.json' if INSTRUMENTED else '.counts.json')


def load():
    try:
        with io.open(PATH, encoding='utf-8') as handle:
            got = json.load(handle)
    except (OSError, ValueError):       # absent, unreadable, or not JSON
        return {}
    return got if isinstance(got, dict) else {}


def record(section, sizes):
    """Merge sizes into one section and return the whole file."""
    # A suite that ran nothing measured nothing.
    sizes = {name: n for name, n in sizes.items() if n}
    got = load()
    have = got.get(section)
    got[section] = dict(have if isinstance(have, dict) else {}, **sizes)
    try:
        with io.open(PATH, 'w', encoding='utf-8') as handle:
            json.dump(got, handle, indent=1, sort_keys=True)
    except OSError:
        pass
    return got


def missing(section, names):
    """(skipped_checks, how_many_have_never_been_measured)."""
    known = load().get(section) or {}
    return (sum(known.get(n, 0) for n in names),
            sum(1 for n in names if n not in known))
