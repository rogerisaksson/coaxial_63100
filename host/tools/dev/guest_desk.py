#!/usr/bin/env python3
"""A guest on the desk as a runner brings it up: guest.py in an Ubuntu container, booked in the ledger.

    python -X utf8 host/tools/dev/guest_desk.py freebsd                  # the new machine's run, as the workflow's
    python -X utf8 host/tools/dev/guest_desk.py freebsd --run 'uname -a' # guest.py's own words, handed on unread
    python -X utf8 host/tools/dev/guest_desk.py windows                  # Windows Server, the twin of a runner
    python -X utf8 host/tools/dev/guest_desk.py windows-arm64 --hold 3600   # Windows on Arm, emulated, left up to be asked
    python -X utf8 host/tools/dev/guest_desk.py --forget                 # what the desk kept of guests, removed

The workflow's step and this are one entry: guest.py, the tree mounted as it stands, in the image a runner is
(IMAGE) with what guest.py --needs names laid by apt. A guest of the machine's own processor is shown the engine's
/dev/kvm - there where the engine's Linux has its KVM module loaded (`modprobe kvm_amd` in the docker-desktop VM;
gone at that VM's restart) -, and guest.py refuses where it is not; an emulated guest asks for none. The container's
processors are booked in the machine's ledger as a relay's container's are, with the commit a relay keeps while the
engine's machine grows - a guest that must wait its turn says what for -; the guest's memory is the engine's, and the
guest is not begun till the engine's machine can give it and keep what it keeps free beside the relay's containers:
what that machine holds already is not asked of the desk again, and no processor is booked while that room is waited
for. One guest of a name at a time: the container bears the name, and the labels by which the ledger removes one
whose desk process is gone. What is fetched, an installer's machine and what a run built are kept in the engine's
volume KEPT (--kept, --built there), by which the next run fetches, lays and compiles nothing; --forget removes it.
The tree's submodules are told to the guest as its index holds them (LINKS): a worktree's git folder is not in the
tree that is mounted. The engine stays in its Linux mode: Windows is QEMU's guest here, never a container of the
engine's.
"""
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import ledger
from tools.dev.bookings import CONTAINER
from tools.dev.guest import RUN
from tools.dev.guest_qemu import KVM
from tools.dev.guest_rows import GUESTS
from tools.dev.guest_ways import LINKS
from tools.dev.linux import BOOKED_GB, HEADROOM_ENGINE_GB
from tools.dev.linux_fresh import IMAGE

#: The engine's volume a guest's images, its installer's machine and what it built are kept in; where the container
#: has it; the container's name, its guest's after it.
KEPT, AT, NAMED = 'coaxial-guest', '/kept', 'coaxial-guest-%s'
#: The container's processors, the guest's with them - a runner's four -, and the memory booked over the guest's
#: own for QEMU itself, GB: twice that where it emulates, its translated code beside the guest.
CORES, OVER_GB = 4, {False: 1, True: 2}
#: What the container runs: QEMU laid, then guest.py on the mounted tree with the words handed on, its logs and
#: what its run built each under its guest's name, as two guests may be up at once; what a run of that guest that
#: was stopped left in the volume removed first.
LAYS = ('export DEBIAN_FRONTEND=noninteractive; rm -rf %s/"$1"%s*; apt-get update -q >/dev/null && '
        'apt-get install -y -q python3 openssh-client >/dev/null && '
        'apt-get install -y -q $(python3 /source/host/tools/dev/guest.py "$1" --needs) >/dev/null && '
        'exec python3 /source/host/tools/dev/guest.py "$@" --cores %d --kept %s --logs %s/logs/"$1" --built %s/built/"$1"')
#: A submodule's mode in git's index.
LINK = '160000'
#: The engine's machine asked what memory it can still give: its own line of it, kB - so many a GB; the longest
#: waited for the line, and between two asks while a guest waits for the room, s.
AVAILABLE, KB, ASKED_S, POLL_S = ('grep', 'MemAvailable', '/proc/meminfo'), 1 << 20, 120, 30


def links(root=REPO):
    """The submodules of the tree at `root` as its index holds them, 'commit path' a line."""
    staged = subprocess.run(['git', 'ls-files', '--stage'], cwd=root, capture_output=True, text=True, check=False).stdout
    return '\n'.join('%s %s' % (entry.split()[1], entry.split('\t', 1)[1])
                     for entry in staged.splitlines() if entry.startswith(LINK))


def words(guest, said, pid):
    """The engine's words for the guest named `guest` asked by the words `said`, this desk's process `pid`: its
    container, the engine's virtualisation shown where the guest runs on it."""
    row = GUESTS[guest]
    return ['docker', 'run', '--rm', '--name', NAMED % guest, '--label', 'coaxial.relay=%d' % pid,
            '--label', 'coaxial.tree=%s' % REPO, *(() if row.emulated else ('--device', KVM)), '--cpus', str(CORES),
            '-e', '%s=%s' % (LINKS, links()), '-v', '%s:/source:ro' % REPO.replace(os.sep, '/'), '-v', '%s:%s' % (KEPT, AT),
            IMAGE, 'bash', '-c', LAYS % (AT, RUN, CORES, AT, AT, AT), 'guest', *said]


def room():
    """The memory the engine's machine can still give, GB, by its own word; None where it does not say."""
    try:
        said = subprocess.run(['docker', 'run', '--rm', IMAGE, *AVAILABLE], capture_output=True, text=True,
                              timeout=ASKED_S, check=False).stdout.split()
    except subprocess.TimeoutExpired:
        return None
    return int(said[1]) / KB if len(said) > 1 and said[1].isdigit() else None


def roomy(gb):
    """Waited for: the engine's machine can give `gb` and keep its headroom, asked each POLL_S and said once."""
    told = False
    while (free := room()) is not None and free < gb + HEADROOM_ENGINE_GB:
        if not told:
            print('guest_desk: waiting for %.0f GB in the engine and %.0f kept free there (%.1f free)'
                  % (gb, HEADROOM_ENGINE_GB, free), flush=True)
        told = True
        time.sleep(POLL_S)


def main(argv=None):
    said = sys.argv[1:] if argv is None else list(argv)
    if said == ['--forget']:
        return subprocess.call(['docker', 'volume', 'rm', '-f', KEPT])
    if not said or said[0] not in GUESTS:
        print('guest_desk: a guest first - of: %s' % ', '.join(sorted(GUESTS)), file=sys.stderr)
        return 2
    row = GUESTS[said[0]]
    gb = row.memory_mb / 1024 + OVER_GB[row.emulated]
    roomy(gb)                                           # before a processor is booked: the engine's room may be long in coming
    with ledger.reserved(CORES, BOOKED_GB, CONTAINER + 'guest-' + said[0], say=lambda waits: print('guest_desk: ' + waits, flush=True)):
        roomy(gb)
        return subprocess.call(words(said[0], said, os.getpid()), env=dict(os.environ, MSYS_NO_PATHCONV='1'))


if __name__ == '__main__':
    sys.exit(main())
