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
#: A container relay's suites' seconds and paces, kept apart as an instrumented run's are: laid from the desk's own,
#: test_views_front's 186 s there set its limit in a container baton of one core at 300 s, where it took 340.
CONTAINER = PATH.with_name(PATH.stem + '.linux.json')


def load(path=None):
    try:
        with io.open(PATH if path is None else path, encoding='utf-8') as handle:
            got = json.load(handle)
    except (OSError, ValueError):       # absent, unreadable, or not JSON
        return {}
    return got if isinstance(got, dict) else {}


def record(section, sizes, path=None):
    """Merge sizes into one section of the record (`path`, the plain one unless told) and return the whole file."""
    # A suite that ran nothing measured nothing.
    sizes = {name: n for name, n in sizes.items() if n}
    got = load(path)
    have = got.get(section)
    got[section] = dict(have if isinstance(have, dict) else {}, **sizes)
    return _written(got, path)


def forget(section, names, path=None):
    """Each of `names` out of one section of the record (`path`, the plain one unless told) - a measure it no longer
    holds -, and the whole file returned."""
    got = load(path)
    have = got.get(section)
    if isinstance(have, dict) and any(name in have for name in names):
        got[section] = {name: n for name, n in have.items() if name not in names}
        _written(got, path)
    return got


def _written(got, path=None):
    """`got` as the record (`path`, the plain one unless told), returned."""
    try:
        with io.open(PATH if path is None else path, 'w', encoding='utf-8') as handle:
            json.dump(got, handle, indent=1, sort_keys=True)
    except OSError:
        pass
    return got


def missing(section, names):
    """(skipped_checks, how_many_have_never_been_measured)."""
    known = load().get(section) or {}
    return (sum(known.get(n, 0) for n in names),
            sum(1 for n in names if n not in known))
