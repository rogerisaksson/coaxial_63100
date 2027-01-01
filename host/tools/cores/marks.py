"""What a machine's parts stood on as they were compiled whole, and whether all of that stands yet.

    marks.laid('quad', parts, left)  # a craft's parts (`bodied.parts`) compiled, those `left` to numpy: what they stand on, written beside what is kept
    marks.stands('quad')             # whether it all does yet: its page's first pass is on their C
    marks.numpys('quad')             # the names of those of them that stay numpy's here
"""
import contextlib
import json
import os
import threading

from tools.cores import beside, kept


def _file(machine):
    """The file the mark of `machine` is in."""
    from machine.body import mechatronics
    return os.path.join(kept.folder(), '%s.compiled' % (machine or mechatronics.ROBOT))


def _mark(machine):
    """What `laid` wrote of `machine`, {} where nothing that reads."""
    try:
        with open(_file(machine), encoding='utf-8') as f:
            got = json.load(f)
    except (OSError, ValueError):
        return {}
    return got if isinstance(got, dict) else {}


def stands(machine=None, card=''):
    """Whether all that `machine`'s parts were compiled whole on stands yet."""
    told = _mark(machine)
    return told.get('stamp') == kept.stamp() and told.get('card', '') == card and all(map(os.path.isfile, told['libs'])) and all(
        beside.holds(path) == held for path, held in told['read'].items())


def numpys(machine=None):
    """The names of `machine`'s parts that stay numpy's on this host."""
    return tuple(_mark(machine).get('numpy', ()))


def laid(machine, parts, left=(), card=''):
    """What `machine`'s `parts` (`bodied.Compiled`), compiled whole, stand on written down."""
    kept.flush()
    told = {'stamp': kept.stamp(), 'libs': sorted({part.c.lib._name for part in parts if part.c is not None}),
            'read': {path: beside.holds(path) for part in parts for path in beside.of(part.fn.__module__, kept.SOURCES)},
            'numpy': sorted(part.name for part in left), 'card': card}
    path = _file(machine)
    whole = '%s.%d.%d' % (path, os.getpid(), threading.get_ident())
    os.makedirs(os.path.dirname(path), exist_ok=True)
    try:
        with open(whole, 'w', encoding='utf-8') as f:
            json.dump(told, f)
        os.replace(whole, path)
    except BaseException:
        with contextlib.suppress(OSError):
            os.remove(whole)
        raise
