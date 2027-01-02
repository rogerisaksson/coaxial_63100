"""The record of every load onto a board: when, by which answer and route, and what it replaced.

    loads.told(port, unit, answer, route, was, now)     # one load, appended
    loads.history()                                     # every load, oldest first
    loads.of(size, crc)                                 # the newest load of that image: its preset, commit, name

One file a machine, beside the terminal's kept settings: every checkout and worktree loads the one board, so a
load by one is what another finds on it. `$COAXIAL_LOADS` names another file (a suite's own).
"""
import json
import os
import time

#: The record's file: a line a load, JSON.
ENV = 'COAXIAL_LOADS'
KEPT = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~/.cache'), 'coaxial_63100',
                    'loads.jsonl')
#: The name a host's own build goes by on its screen; the record names that image by its commit, which every
#: checkout reads alike.
HERE = 'this checkout'
#: The routes a load takes (docs/BOOT.md).
BOOTLOADER, SWD = 'bootloader', 'swd'


def where():
    """The record's path now."""
    return os.environ.get(ENV) or KEPT


def history():
    """Every load recorded, oldest first; none where nothing was."""
    try:
        with open(where(), encoding='utf-8') as handle:
            rows = [line for line in handle if line.strip()]
    except OSError:
        return []
    found = []
    for row in rows:
        try:
            found.append(json.loads(row))
        except ValueError:
            continue                         # a line torn by a process killed mid-write
    return found


def named(side):
    """One side of a load, `side` its fields, named by its commit where it went by a host's own build (HERE)."""
    return dict(side, name=side.get('commit')) if side.get('name') == HERE else side


def of(size, crc):
    """What the newest load of the image of `size` and `crc` put on a board, or None where none was recorded."""
    for row in reversed(history()):
        now = row.get('now', {})
        if (now.get('size'), now.get('crc')) == (size, crc):
            return named(now)
    return None


def told(port, unit, answer, route, was, now):
    """One load recorded: images `was` and `now` (`images.Image`), the answer that asked for it and its route.
    A record that cannot be written stops no load. An emulated node's load is recorded only in a file named
    ($COAXIAL_LOADS): the machine's record is of the boards on its desk."""
    if '://' in str(port) and not os.environ.get(ENV):
        return None
    row = {'at': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'port': str(port), 'unit': unit, 'answer': answer,
           'route': route, 'was': named(was._asdict()), 'now': named(now._asdict())}
    try:
        os.makedirs(os.path.dirname(os.path.abspath(where())), exist_ok=True)
        with open(where(), 'a', encoding='utf-8', newline='\n') as handle:
            handle.write(json.dumps(row, sort_keys=True) + '\n')
    except OSError:
        return None
    return row
