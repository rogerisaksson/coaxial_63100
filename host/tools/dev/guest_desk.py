#!/usr/bin/env python3
"""A guest on the desk as a runner brings it up: guest.py in an Ubuntu container, booked in the ledger.

    python -X utf8 host/tools/dev/guest_desk.py freebsd                  # the new machine's run, as the workflow's
    python -X utf8 host/tools/dev/guest_desk.py freebsd --run 'uname -a' # guest.py's own words, handed on unread
    python -X utf8 host/tools/dev/guest_desk.py --forget                 # what the desk kept of guests, removed

The workflow's step and this are one entry: guest.py, the tree mounted as it stands, in the image a runner is
(IMAGE) with what guest.py --needs names laid by apt. The container is shown the engine's /dev/kvm - there where the
engine's Linux has its KVM module loaded (`modprobe kvm_amd` in the docker-desktop VM; gone at that VM's restart) -,
and guest.py refuses where it is not: nothing is emulated. The container's processors and the guest's memory are booked in the
machine's ledger as a relay's container's are, one guest at a time. What a run built and the machine it laid are
kept in the engine's volume KEPT (--built, --keep there), by which the next run compiles nothing; --forget removes it.
"""
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import ledger
from tools.dev.guest import KVM, MEMORY_MB
from tools.dev.linux_fresh import IMAGE

#: The engine's volume a guest's disk, what it built and the machine it laid are kept in; where the container has it.
KEPT, AT = 'coaxial-guest', '/kept'
#: The container's processors, the guest's with them - a runner's four -, and the memory booked over the guest's
#: own for QEMU itself, GB.
CORES, OVER_GB = 4, 1
#: What the container runs: QEMU laid, then guest.py on the mounted tree with the words handed on.
LAYS = ('export DEBIAN_FRONTEND=noninteractive; apt-get update -q >/dev/null && '
        'apt-get install -y -q python3 openssh-client >/dev/null && '
        'apt-get install -y -q $(python3 /source/host/tools/dev/guest.py freebsd --needs) >/dev/null && '
        'exec python3 /source/host/tools/dev/guest.py "$@" --cores %d --kept %s --logs %s/logs --built %s/built')


def main(argv=None):
    words = sys.argv[1:] if argv is None else list(argv)
    if words == ['--forget']:
        return subprocess.call(['docker', 'volume', 'rm', '-f', KEPT])
    run = ['docker', 'run', '--rm', '--device', KVM, '--cpus', str(CORES), '-v', '%s:/source:ro' % REPO.replace(os.sep, '/'),
           '-v', '%s:%s' % (KEPT, AT), IMAGE, 'bash', '-c', LAYS % (CORES, AT, AT, AT), 'guest', *words]
    with ledger.reserved(CORES, MEMORY_MB / 1024 + OVER_GB, 'guest ' + ' '.join(words[:1])):
        return subprocess.call(run, env=dict(os.environ, MSYS_NO_PATHCONV='1'))


if __name__ == '__main__':
    sys.exit(main())
