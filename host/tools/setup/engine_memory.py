"""The container engine's virtual machine: no more memory than the gate asks.

On Windows the engine runs in WSL's machine, which takes half the RAM unless %USERPROFILE%\\.wslconfig says less and
holds what it once took against the commit every native job is let in by. `wanted_gb` is the least that still holds a
relay's container batons, by the relay's own rule (tools/dev/linux.py, `room`): less would run fewer, more only fills
with file cache. A setting already in the file is its owner's and stays. Docker Desktop's machine on macOS and Linux is
set in its own window, so there it is told; an engine on the host's own kernel has no machine to hold.
"""
import itertools
import os
import re
import sys
import time

from tools.setup import packages, ran, said

#: WSL's settings for every distribution, the file before a change kept in setup's own folder.
CONFIG, BEFORE = os.path.join(os.path.expanduser('~'), '.wslconfig'), 'wslconfig-before-%d'
#: The sections and keys set: the machine's limit; how its file cache goes back to Windows, and the way it does.
LIMIT, RECLAIM = ('wsl2', 'memory'), ('experimental', 'autoMemoryReclaim')
WAY = 'gradual'
#: What an engine in a machine of its own names as its system.
DESKTOP = 'Docker Desktop'
NAME, GIB = 'engine memory', 1024 ** 3
_SECTION = re.compile(r'^\s*\[([^\]]+)\]\s*$')


def wanted_gb():
    """The least GB of engine memory that holds a relay's batons, by `linux.room`, all else plenty."""
    from tools.dev import linux, linux_pool
    batons = linux_pool.BATONS
    return next(gb for gb in itertools.count(1)
                if linux.room(width=batons * linux.RUNNER_CORES, free=sys.maxsize, engine_gb=gb) >= batons)


def _key(line):
    """The key a line of the file sets, lower case; '' for a comment, a head or none."""
    return '' if line.lstrip().startswith(('#', ';')) or '=' not in line else line.partition('=')[0].strip().lower()


def held(text, section, key):
    """The value `key` has in `section` of the settings `text`; None where it is not set."""
    at = ''
    for line in text.splitlines():
        head = _SECTION.match(line)
        if head:
            at = head.group(1).strip().lower()
        elif at == section.lower() and _key(line) == key.lower():
            return line.partition('=')[2].strip()
    return None


def put(text, section, key, value):
    """`text` with `key` set in `section` where it is not set: under the section's head, or a section of its own last."""
    if held(text, section, key) is not None:
        return text
    lines, row = text.splitlines(), '%s=%s' % (key, value)
    for k, line in enumerate(lines):
        head = _SECTION.match(line)
        if head and head.group(1).strip().lower() == section.lower():
            return '\n'.join(lines[:k + 1] + [row] + lines[k + 1:]) + '\n'
    return '\n'.join(lines + ([''] if lines else []) + ['[%s]' % section, row]) + '\n'


def settled(text, total_gb, wanted):
    """The settings `text` as they should stand on a machine of `total_gb`: the limit only where WSL's own, half the
    RAM, is more than `wanted`."""
    if total_gb / 2 > wanted:
        text = put(text, *LIMIT, '%dGB' % wanted)
    return put(text, *RECLAIM, WAY)


def _read():
    """The settings as they stand, '' where there is no file."""
    try:
        with open(CONFIG, encoding='utf-8-sig') as f:
            return f.read()
    except FileNotFoundError:
        return ''


def _written(before, text):
    """The settings written, the file before kept."""
    if before:
        os.makedirs(ran.KEPT, exist_ok=True)
        with open(os.path.join(ran.KEPT, BEFORE % time.time()), 'w', encoding='utf-8') as f:
            f.write(before)
    with open(CONFIG, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)


def _wsl(report, total_gb, wanted):
    """WSL's settings on Windows, put where they are not."""
    before = _read()
    text = settled(before, total_gb, wanted)
    told = 'at most %s, its cache given back: %s' % (held(text, *LIMIT) or '%d GB, half the RAM' % (total_gb // 2),
                                                     held(text, *RECLAIM))
    if text == before:
        report.row(said.OK, NAME, told)
        return
    report.row(said.MISSING, NAME, "WSL takes half the RAM and keeps it: %s" % CONFIG)
    if report.check:
        report.left("in %s: %s" % (CONFIG, ', '.join(line for line in text.splitlines() if line and line not in before)))
        return
    _written(before, text)
    report.row(said.DONE, NAME, told)
    report.left('wsl --shutdown, then the container engine started again: its new memory limit is read as WSL starts',
                later=True)


def laid(report, engine):
    """The engine's machine held to what the gate asks, by the host's packages; `engine` the program that answers."""
    if not packages.whole():
        report.row(said.MISSING, NAME, 'after the python packages above')
        return
    from coaxial import memory
    total = memory.physical()[0]
    wanted = wanted_gb()
    if os.name == 'nt':
        if total:
            _wsl(report, total / GIB, wanted)
        return
    code, words = ran.asked([engine, 'info', '--format', '{{.MemTotal}} {{.OperatingSystem}}'])
    has, _, system = ran.last(words).partition(' ')
    if code or not has.isdigit():
        return
    if DESKTOP not in system:
        report.row(said.OK, NAME, "the host's own: no machine between, each container held to its limit")
        return
    report.row(said.OK if round(int(has) / GIB) <= wanted else said.NOTE, NAME, '%.0f GB, %d hold every baton'
               % (int(has) / GIB, wanted))
    if round(int(has) / GIB) > wanted:
        report.left('Docker Desktop, Settings, Resources: memory limit %d GB' % wanted, later=True)
