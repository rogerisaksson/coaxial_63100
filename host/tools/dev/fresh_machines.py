#!/usr/bin/env python3
"""The new machines setup is tried on in CI, and which of them a run takes: a few, all, or those named.

    python host/tools/dev/fresh_machines.py few                # one a system: what a push to main is held to
    python host/tools/dev/fresh_machines.py all                # every one: each week, and by hand
    python host/tools/dev/fresh_machines.py 'windows debian'   # by a word of their names

.github/workflows/setup.yml asks this for its matrices, a line a kind of job as GitHub's outputs take them. What breaks
a setup is as often what it fetches as what is changed here - Homebrew began to ask before it installs, Fedora went to
an OpenSSL Renode does not know, openSUSE's newlib lost a function -, so all of them run each week with nothing pushed;
a push takes one a system, eleven more jobs beside the gate's being most of what GitHub runs at once. Standard library
alone.
"""
import json
import re
import sys

#: The machines by the name a run shows: the kind of job that takes it, and what its matrix says of it.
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
}
#: One a system; the words that ask for machines beside their names, each by the parts of a name it stands for.
FEW = ('ubuntu-latest', 'windows-latest', 'macos-latest')
ALSO = {'all': ('',), 'few': FEW, 'linux': ('ubuntu', 'debian', 'fedora', 'archlinux', 'opensuse'), 'mac': ('macos',), 'arm': ('-arm', 'macos-latest')}


def taken(words):
    """The names of MACHINES that `words` ask for, in their order: 'few', 'all', or any word a name holds."""
    asked = [word for word in re.split(r'[\s,]+', words.strip().lower()) if word] or ['all']
    names = set()
    for word in asked:
        found = [name for name in MACHINES if any(part in name for part in ALSO.get(word, (word,)))]
        found = [name for name in found if word != 'few' or name in FEW]     # not the Mac a longer name tells
        if not found:
            raise SystemExit('fresh_machines: no machine by %r - %s, or of: %s'
                             % (word, ', '.join(ALSO), ', '.join(MACHINES)))
        names.update(found)
    return [name for name in MACHINES if name in names]


def matrices(words):
    """{kind of job: [{'name': ..., what its matrix says}]} of the machines `words` ask for, a kind none of them is empty."""
    laid = {kind: [] for kind, _told in MACHINES.values()}
    for name in taken(words):
        kind, told = MACHINES[name]
        laid[kind].append({'name': name, **told})
    return laid


def main(argv=None):
    for kind, rows in matrices(' '.join(sys.argv[1:] if argv is None else argv)).items():
        print('%s=%s' % (kind, json.dumps(rows)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
