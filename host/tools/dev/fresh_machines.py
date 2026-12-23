#!/usr/bin/env python3
"""The new machines setup is tried on in CI, and which of them a run takes: a few, all, or those named.

    python host/tools/dev/fresh_machines.py few                # one a system
    python host/tools/dev/fresh_machines.py tenth              # each platform on its own metal: each tenth push to main
    python host/tools/dev/fresh_machines.py all                # every one: each week, and by hand
    python host/tools/dev/fresh_machines.py 'windows debian'   # by a word of their names

.github/workflows/setup.yml asks this for its matrices, a line a kind of job as GitHub's outputs take them. What breaks
a setup is as often what it fetches as what is changed here - Homebrew began to ask before it installs, Fedora went to
an OpenSSL Renode does not know, openSUSE's newlib lost a function -, so all of them run each week with nothing pushed;
a push to main takes none but each tenth (the gate asks: tools/dev/tenth.py), then each system and processor on its
own metal, seven jobs beside the gate's; the distributions - other images on x86-64 Linux's metal - and the bare Mac -
macos-latest's metal again - are the week's, the twelve beside the gate's being most of what GitHub runs at once.
Standard library alone.
"""
import json
import re
import sys

#: The machines by the name a run shows: the kind of job that takes it, and what its job is told of it (`told`).
#: A guest is a system GitHub has no runner of, a virtual machine on the runner `os` (tools/dev/guest.py).
MACHINES = {
    'ubuntu-latest': ('unix', {'os': 'ubuntu-latest'}),
    'ubuntu-24.04-arm': ('unix', {'os': 'ubuntu-24.04-arm'}),
    'macos-latest': ('unix', {'os': 'macos-latest'}),
    'macos-latest bare': ('unix', {'os': 'macos-latest', 'bare': True}),
    'macos-15-intel': ('unix', {'os': 'macos-15-intel'}),
    'windows-latest': ('windows', {'os': 'windows-latest'}),
    'windows-11-arm': ('windows', {'os': 'windows-11-arm'}),
    'debian 12': ('distributions', {'image': 'debian:12'}),
    'fedora': ('distributions', {'image': 'fedora:latest'}),
    'archlinux': ('distributions', {'image': 'archlinux:latest'}),
    'opensuse': ('distributions', {'image': 'opensuse/tumbleweed:latest'}),
    'freebsd 15': ('guests', {'guest': 'freebsd', 'os': 'ubuntu-latest'}),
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


def matrices(words):
    """{kind of job: [{'machine': name}]} of the machines `words` ask for, a kind none of them is empty. A matrix holds the
    name alone: GitHub shows a job by its kind's word and its matrix after it, and one it skips by its word as written -
    named by its matrix, a kind none was asked of showed `matrix.name`."""
    laid = {kind: [] for kind, _told in MACHINES.values()}
    for name in taken(words):
        laid[MACHINES[name][0]].append({'machine': name})
    return laid


def told(words):
    """{name: what its matrix says of it} of the machines `words` ask for: the jobs look their machine up in it."""
    return {name: MACHINES[name][1] for name in taken(words)}


def main(argv=None):
    words = ' '.join(sys.argv[1:] if argv is None else argv)
    for kind, rows in matrices(words).items():
        print('%s=%s' % (kind, json.dumps(rows)))
    print('told=%s' % json.dumps(told(words)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
