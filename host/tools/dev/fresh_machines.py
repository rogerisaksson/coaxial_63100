#!/usr/bin/env python3
"""The new machines setup is tried on in CI, and which of them a run takes: a few, all, or those named.

    python host/tools/dev/fresh_machines.py few                # one a system
    python host/tools/dev/fresh_machines.py tenth              # each platform on its own metal: each tenth push to main
    python host/tools/dev/fresh_machines.py all                # every one: each week, and by hand
    python host/tools/dev/fresh_machines.py 'windows debian'   # by a word of their names
    python host/tools/dev/fresh_machines.py --row 'macos-latest bare'   # one machine's own row, by its whole name

.github/workflows/setup.yml asks this for its matrix, a line as GitHub's outputs take it: one job over every machine the
run takes, named by the family of systems it runs and the machine - Linux (debian 12), *nix (freebsd 15), Windows
(windows-11-arm) -, the kind of setup it is choosing its steps and never standing in its name. What breaks
a setup is as often what it fetches as what is changed here - Homebrew began to ask before it installs, Fedora went to
an OpenSSL Renode does not know, openSUSE's newlib lost a function -, so all of them run each week with nothing pushed;
a push to main takes none but each tenth (the gate asks: tools/dev/tenth.py), then each system and processor on its
own metal, seven jobs beside the gate's; the distributions - other images on x86-64 Linux's metal - and the bare Mac -
macos-latest's metal again - are the week's, the twelve beside the gate's being most of what GitHub runs at once.
GitHub runs short of Macs, and a run is called a failure for a job no machine came for: those are named apart,
each asked for in a run of its own (tools/dev/given.py). Standard library alone.
"""
import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev.spread_left import MACOS  # noqa: E402 - GitHub runs short of its runners, by how their names begin

#: The families of systems a job is named by.
LINUX, UNIX, WINDOWS = 'Linux', '*nix', 'Windows'
#: The machines by the name a run shows: the kind of setup that takes it - a runner's own system, a distribution's
#: image on the x86-64 Linux runner, a guest -, and what its job is told of it: the family its name begins with, the
#: runner `os` and what the kind asks. A guest is a system GitHub has no runner of, a virtual machine on the runner
#: (tools/dev/guest.py).
MACHINES = {
    'ubuntu-latest': ('unix', {'family': LINUX, 'os': 'ubuntu-latest'}),
    'ubuntu-24.04-arm': ('unix', {'family': LINUX, 'os': 'ubuntu-24.04-arm'}),
    'macos-latest': ('unix', {'family': UNIX, 'os': 'macos-latest'}),
    'macos-latest bare': ('unix', {'family': UNIX, 'os': 'macos-latest', 'bare': True}),
    'macos-15-intel': ('unix', {'family': UNIX, 'os': 'macos-15-intel'}),
    'windows-latest': ('windows', {'family': WINDOWS, 'os': 'windows-latest'}),
    'windows-11-arm': ('windows', {'family': WINDOWS, 'os': 'windows-11-arm'}),
    'debian 12': ('distributions', {'family': LINUX, 'os': 'ubuntu-latest', 'image': 'debian:12'}),
    'fedora': ('distributions', {'family': LINUX, 'os': 'ubuntu-latest', 'image': 'fedora:latest'}),
    'archlinux': ('distributions', {'family': LINUX, 'os': 'ubuntu-latest', 'image': 'archlinux:latest'}),
    'opensuse': ('distributions', {'family': LINUX, 'os': 'ubuntu-latest', 'image': 'opensuse/tumbleweed:latest'}),
    'freebsd 15': ('guests', {'family': UNIX, 'os': 'ubuntu-latest', 'guest': 'freebsd'}),
}
#: One a system; the words that ask for machines beside their names, each by the parts of a name it stands for.
FEW = ('ubuntu-latest', 'windows-latest', 'macos-latest')
#: Each tenth push to main: each system and processor on its own metal, FreeBSD a guest of x86-64 Linux's own
#: virtualisation. Side by side the run takes as long as its longest job: FreeBSD's, 35 to 37 minutes where it compiles
#: the requirements' sources anew and 6 to 8 where a run kept them; arm64 Windows' 25 to 27 (runs 51162779433,
#: 51183054324, 51207892466, 51224964627, 50690001305, 51128638251).
TENTH = FEW + ('ubuntu-24.04-arm', 'macos-15-intel', 'windows-11-arm', 'freebsd 15')
#: The words that name their machines whole, not by a part of a name.
WHOLE = {'few': FEW, 'tenth': TENTH}
ALSO = {'all': ('',), **WHOLE, 'linux': ('ubuntu', 'debian', 'fedora', 'archlinux', 'opensuse'), 'mac': ('macos',), 'arm': ('-arm', 'macos-latest'),
        'bsd': ('freebsd',)}


def taken(words):
    """The names of MACHINES that `words` ask for, in their order: 'few', 'tenth', 'all', or any word a name holds."""
    asked = [word for word in re.split(r'[\s,]+', words.strip().lower()) if word] or ['all']
    names = set()
    for word in asked:
        found = [name for name in MACHINES if any(part in name for part in ALSO.get(word, (word,)))]
        found = [name for name in found if word not in WHOLE or name in WHOLE[word]]    # not the Mac a longer name tells
        if not found:
            raise SystemExit('fresh_machines: no machine by %r - %s, or of: %s'
                             % (word, ', '.join(ALSO), ', '.join(MACHINES)))
        names.update(found)
    return [name for name in MACHINES if name in names]


def row(name):
    """{'machine': `name`, 'kind': its kind, and what its job is told}; a name of no machine's refused."""
    if name not in MACHINES:
        raise SystemExit('fresh_machines: no machine is named %r - one of: %s' % (name, ', '.join(MACHINES)))
    return {'machine': name, 'kind': MACHINES[name][0], **MACHINES[name][1]}


def matrix(words):
    """The rows (`row`) of the machines `words` ask for, in their order: the one job's, each named by its family and
    machine. A job a kind would stand skipped in a run that takes none of its kind, and GitHub shows a skipped job's name
    as written - `${{ matrix.family }}`."""
    return [row(name) for name in taken(words)]


def main(argv=None):
    """The rows of the machines GitHub has at hand and the names of those it runs short of, a line of GitHub's output
    file each; or one machine's row alone (--row)."""
    words = sys.argv[1:] if argv is None else list(argv)
    if words[:1] == ['--row']:
        print(json.dumps([row(' '.join(words[1:]))]))
        return 0
    rows = matrix(' '.join(words))
    scarce = [laid for laid in rows if str(laid['os']).startswith(MACOS)]
    print('machines=%s' % json.dumps([laid for laid in rows if laid not in scarce]))
    print('scarce=%s' % json.dumps([laid['machine'] for laid in scarce]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
