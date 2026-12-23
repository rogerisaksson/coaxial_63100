#!/usr/bin/env python3
"""A system GitHub has no runner of, a virtual machine on a Linux one: fetched, booted, setup tried.

    python3 host/tools/dev/guest.py freebsd --logs DIR             # on the machine's own virtualisation
    python3 host/tools/dev/guest.py freebsd --run 'uname -a'       # a command in it in place of the new machine's run
    python3 host/tools/dev/guest.py freebsd --built DIR            # the wheels and the library a run built, kept for the next
    python3 host/tools/dev/guest.py freebsd --keep DIR             # a run that held leaves the machine it laid there
    python3 host/tools/dev/guest.py freebsd --from DIR --run '...' # a kept machine booted, ready: no setup, the tree anew
    sudo apt-get install -y $(python3 host/tools/dev/guest.py freebsd --needs)   # what a Linux runner lays for it first

The guest is its project's own image (GUESTS: a release, its file, its sha256), grown to ROOM_GB and told by
a seed disk who signs in (its cloud-init: the user WHO, this run's key). The guest runs on the machine's virtualisation, KVM,
at about the machine's own pace; where there is none the run is refused, as nothing here emulates a guest: GitHub's
arm64 runners show no /dev/kvm (ubuntu-24.04-arm, asked there), so a guest is x86-64's alone. The tree goes in as it stands, git's folder with it, and
RUN is run in it as root: what a person's FreeBSD has before the clone (LAID, by pkg), then tools/dev/fresh.py from
the install page to the front page. The guest's console and the run's logs are kept in --logs. Standard library alone;
QEMU, its disk tool, a seed's writer and ssh are the machine's, by its own manager (--needs: tools/setup/system.py GUEST).

A machine that setup laid whole is kept (--keep: the guest shut down, its disk and its key in a folder) for the runs
that only need it ready - a workflow's cache holds the folder, keyed by all that defines it -, and booted from there
(--from): the tree sent anew over the one it holds, what setup laid beside it left standing.

What holds in the guest, measured: setup from nothing to the front page (tools/dev/fresh.py's six steps), the
firmware's images, the twelve host cores unwarned, the host's own suite and the libm suite, MuJoCo stepping. What does
not yet, each by its measured reason, so the relay's parts are not run there: the robot's law in C asks numpy's own
OpenBLAS beside it, and a numpy built of its source there carries none; no CAD kernel is made for the system, so
nothing of the robot is drawn; MuJoCo's Python takes a renderer by EGL on Linux alone; Renode has no build there.
"""
import argparse
import ipaddress
import lzma
import os
import platform
import shutil
import socket
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import REPO  # noqa: E402 - the standard library's alone: the runner has nothing of host/ laid
from tools.cores.compiler import ISA_VAR  # noqa: E402
from tools.dev.fresh import SAID  # noqa: E402
from tools.dev.linux_fresh import WORK  # noqa: E402
from tools.setup import system  # noqa: E402
from tools.setup.fetched import fetched  # noqa: E402

#: The guests: a release's image and its sha256, as its project's CHECKSUM.SHA256 says.
GUESTS = {
    'freebsd': ('https://download.freebsd.org/releases/VM-IMAGES/15.2-RELEASE/amd64/Latest/'
                'FreeBSD-15.2-RELEASE-amd64-BASIC-CLOUDINIT-ufs.qcow2.xz',
                'e07479cac65f61f44623b3251aeae53223887e0fc2347d84ed190f01e9d1425b'),
}
#: The machine's virtualisation and the processor a guest is of; QEMU's program, and its words on that virtualisation.
KVM, MACHINE = '/dev/kvm', 'x86_64'
QEMU = ('qemu-system-x86_64', '-machine', 'q35', '-accel', 'kvm', '-cpu', 'host')
#: What the machine is asked for beside QEMU itself: its disk tool, the seed's writer, ssh and its keys' maker.
NEEDS = ('qemu-img', 'genisoimage', 'ssh', 'ssh-keygen')
#: This machine, as a guest's forwarded port and a run's ssh name it.
LOOPBACK = str(ipaddress.IPv4Address(socket.INADDR_LOOPBACK))
#: The guest's disk, GB, and its memory, MB; the processors it leaves the machine. FreeBSD fills what memory it is
#: given with files read, so QEMU holds all of it: 12.6 GB resident of 12 given, where the builds' own stood under 3
#: (692 MB active, 1.7 GB wired, 8 compilers at once). Eight is given: four compilers' need twice over.
ROOM_GB, MEMORY_MB, LEFT = 40, 8192, 0
#: Who signs in, as the seed says; the seed's label, by which a guest's cloud-init knows it. The tree goes to WORK.
WHO, LABEL = 'freebsd', 'cidata'
SEED = '#cloud-config\nssh_authorized_keys:\n  - %s\n'
#: How long a guest may take to answer ssh, and between two asks, s; a download's chunk. How long one ask of it, the
#: tree's way in or the logs' way back, and its command may take, s: each wait ends, and says which it was.
UP_S, ASK_S, CHUNK = 600, 5, 1 << 20
ANSWER_S, TREE_S, RUN_S = 30, 900, 7200
#: ssh as a run asks it: no question, no host kept, a silent link kept alive.
SSH = ('-o', 'StrictHostKeyChecking=no', '-o', 'UserKnownHostsFile=/dev/null', '-o', 'LogLevel=ERROR',
       '-o', 'ServerAliveInterval=30', '-o', 'ConnectTimeout=10', '-o', 'BatchMode=yes')
#: What a person's FreeBSD has before the clone, by its own manager: git, the shell the tree's scripts are in, a python
#: CI runs. Then the new machine's run, its logs beside the tree.
LAID = 'env ASSUME_ALWAYS_YES=yes pkg install -y git bash python314'
#: The robot's C built for the reference's target, stated: the guest has the runner's own processor, AVX-512 on one
#: runner and none on the next, and what its compiler would find is no target of the tree's.
TARGET = '%s=avx2' % ISA_VAR
#: The new login's folder in the guest, and what a run builds under it that the next need not build again, each by the
#: name a kept folder holds it under (--built): pip's own cache, the wheels it made of the requirements' sources among
#: them - PyPI has no wheel for FreeBSD, and a cold run compiles 43 minutes of them -, and MuJoCo's library.
NEW = '/root/new'
BUILT = {'pip': NEW + '/.cache/pip', 'mujoco': NEW + '/.local/share/mujoco'}
RUN = LAID + ' && env %s python3.14 -X utf8 host/tools/dev/fresh.py --home %s --logs %s/fresh' % (TARGET, NEW, WORK)
#: What setup says as it goes, in the guest: its last line is told here each BEAT_S, s, and a run whose line stands
#: still QUIET_S is stopped with that line - past the longest one build says nothing, scipy's 437 s as measured there.
SAID_IN = os.path.relpath(SAID, REPO).replace(os.sep, '/')
SAYS, BEAT_S, QUIET_S = '%s/%s' % (WORK, SAID_IN), 60, 900
#: What is kept of a run: the guest's console, and its logs' folder brought back.
CONSOLE, LOGS = 'console.log', 'fresh'
#: A kept machine's files in its folder, its disk and its key; how long a guest may take to shut down, s.
DISK, KEY, OFF_S = 'disk.qcow2', 'key', 300


def virtualised():
    """Whether this machine runs a guest on its own virtualisation."""
    return platform.machine() == MACHINE and os.access(KVM, os.R_OK | os.W_OK)


def disk(name, kept):
    """The image of the guest `name` in the folder `kept`, fetched and held to its sum, grown: its path."""
    source, digest = GUESTS[name]
    packed = fetched(source, digest, kept)
    path = packed[:-len('.xz')]
    with lzma.open(packed) as read, open(path, 'wb') as written:
        shutil.copyfileobj(read, written, CHUNK)
    os.remove(packed)
    subprocess.run(['qemu-img', 'resize', path, '%dG' % ROOM_GB], check=True, stdout=subprocess.DEVNULL)
    return path


def keyed(kept):
    """A key of this run's own in the folder `kept`: (its path, its public line)."""
    path = os.path.join(kept, 'key')
    subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', path], check=True)
    with open(path + '.pub', encoding='ascii') as f:
        return path, f.read().strip()


def seed(kept, public):
    """The seed disk in the folder `kept` that tells a guest's cloud-init who signs in, by the key `public`: its path."""
    said = {'user-data': SEED % public, 'meta-data': 'instance-id: guest\nlocal-hostname: guest\n'}
    for name, text in said.items():
        with open(os.path.join(kept, name), 'w', encoding='ascii', newline='\n') as f:
            f.write(text)
    path = os.path.join(kept, 'seed.iso')
    subprocess.run(['genisoimage', '-quiet', '-output', path, '-volid', LABEL, '-joliet', '-rock',
                    *(os.path.join(kept, name) for name in said)], check=True)
    return path


def port():
    """A port of this machine nothing listens on."""
    with socket.socket() as probe:
        probe.bind((LOOPBACK, 0))
        return probe.getsockname()[1]


def words(image, seeded, at, console, cores=0):
    """QEMU's words for a guest on the disk `image` and the seed `seeded` (None: a kept machine, told already), its ssh
    at this machine's port `at`, its console written to `console`; `cores` its processors, the machine's where 0."""
    told = ['-drive', 'if=none,id=seed,format=raw,readonly=on,media=cdrom,file=' + seeded,
            '-device', 'virtio-scsi-pci', '-device', 'scsi-cd,drive=seed'] if seeded else []
    return [*QEMU, '-smp', str(cores or max(1, (os.cpu_count() or 1) - LEFT)),
            '-m', str(MEMORY_MB), '-display', 'none', '-serial', 'file:' + console,
            '-drive', 'if=virtio,format=qcow2,file=' + image, *told,
            '-netdev', 'user,id=net,hostfwd=tcp:%s:%d-:22' % (LOOPBACK, at), '-device', 'virtio-net-pci,netdev=net']


def asked(key, at, command, **how):
    """`command` run in the guest by ssh, by `key` at the port `at`: the process ended, its code not judged; `how`
    gives its bound (timeout, s), past which subprocess.TimeoutExpired is the caller's to tell."""
    return subprocess.run(['ssh', *SSH, '-i', key, '-p', str(at), '%s@%s' % (WHO, LOOPBACK), command], check=False, **how)


def answers(run, key, at, seconds):
    """Whether the guest `run` takes a command by ssh within `seconds`: asked till it does or its QEMU ends."""
    until = time.monotonic() + seconds
    while time.monotonic() < until and run.poll() is None:
        try:
            if asked(key, at, 'true', stdin=subprocess.DEVNULL, capture_output=True, timeout=ANSWER_S).returncode == 0:
                return True
        except subprocess.TimeoutExpired:
            pass                                        # a guest half up takes the link and says nothing yet
        time.sleep(ASK_S)
    return False


def sent(key, at, folder=REPO, to=WORK, without=('./.cache', './.venv')):
    """The folder `folder` unpacked in the guest at `to` as root's, what is named `without` left out - the tree as it
    stands, git's folder with it and what is kept of other runs without, where none is told -, each file root's own
    there, as git asks of a tree it reads: tar's code there."""
    with subprocess.Popen(['tar', '-C', folder, *('--exclude=' + name for name in without), '-cf', '-', '.'],
                          stdout=subprocess.PIPE) as packing:
        try:
            code = asked(key, at, as_root('mkdir -p %s && tar -xof - -C %s' % (to, to)), stdin=packing.stdout,
                         timeout=TREE_S).returncode
        except subprocess.TimeoutExpired:
            packing.kill()
            code = 1
    return packing.returncode or code


def as_root(command):
    """`command` as the guest's root runs it, in a shell of its own: the image's root has no password, WHO may ask."""
    return "su -l root -c '%s'" % command.replace("'", "'\\''")


def brought(key, at, into, under=WORK, names=(LOGS, SAID_IN)):
    """What there is of `names` under the guest's folder `under` brought back into the folder `into` - the run's logs
    where none is told."""
    os.makedirs(into, exist_ok=True)
    try:
        packed = asked(key, at, as_root('tar -cf - -C %s %s' % (under, ' '.join(names))), timeout=TREE_S,
                       stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL).stdout
    except subprocess.TimeoutExpired:
        print('guest: %s did not come back in %d s' % (under, TREE_S), file=sys.stderr)
        return
    if packed:
        subprocess.run(['tar', '-xf', '-', '-C', into], input=packed, check=False)


def heard(key, at, says):
    """The last line of the guest's file `says`, '' where there is none yet or the guest does not answer."""
    try:
        told = asked(key, at, as_root('tail -n 1 %s' % says), stdin=subprocess.DEVNULL, capture_output=True,
                     timeout=ANSWER_S).stdout
    except subprocess.TimeoutExpired:
        return ''
    return told.decode('utf-8', 'replace').strip()


def watched(run, key, at, args):
    """The exit code of the guest's command `run`, what it says (`args.says`) told each BEAT_S as it changes; 1 where
    it is stopped: its line stood still QUIET_S, or it ran past `args.within` - said with the line it stopped at."""
    began = moved = time.monotonic()
    last = ''
    while True:
        try:
            return run.wait(BEAT_S)
        except subprocess.TimeoutExpired:
            line, now = heard(key, at, args.says) if args.says else '', time.monotonic()
        if line != last:
            last, moved = line, now
            print('%s guest: %s' % (time.strftime('%H:%M:%S'), line), flush=True)
        still, long = bool(args.says) and now - moved > QUIET_S, now - began > args.within
        if still or long:
            run.kill()
            print('guest: stopped, %s - its last line: %s' % (
                'nothing said for %d s' % QUIET_S if still else 'not ended in %d s' % args.within, last), file=sys.stderr)
            return 1


def tried(args, kept):
    """The guest of `args` booted on what the folder `kept` holds and its command run in it: the command's exit code,
    1 where the guest never answered or took no tree."""
    key, image, seeded = machine(args, kept)
    at, console = port(), os.path.join(args.logs, CONSOLE)
    with subprocess.Popen(words(image, seeded, at, console, args.cores), stdin=subprocess.DEVNULL) as run:
        try:
            if not answers(run, key, at, UP_S):
                print('guest: %s never answered ssh - its console is %s' % (args.guest, console), file=sys.stderr)
                return 1
            code = ran(args, key, at)
            if code == 0 and args.keep:
                code = stopped(run, key, at)
        finally:
            run.terminate()
    if code == 0 and args.keep:
        os.makedirs(args.keep, exist_ok=True)
        for path, name in ((image, DISK), (key, KEY), (key + '.pub', KEY + '.pub')):
            shutil.move(path, os.path.join(args.keep, name))
    return code


def machine(args, kept):
    """(key, disk, seed) of the guest of `args`: a kept machine's own, no seed to tell it again; else a new one's in
    the folder `kept`, the project's image and a key of this run."""
    if args.kept_at:
        return os.path.join(args.kept_at, KEY), os.path.join(args.kept_at, DISK), None
    key, public = keyed(kept)
    return key, disk(args.guest, kept), seed(kept, public)


def stopped(run, key, at):
    """The guest `run` shut down as its system does it, its disk whole: 0, or 1 where it did not end in OFF_S."""
    try:
        asked(key, at, as_root('shutdown -p now'), stdin=subprocess.DEVNULL, timeout=ANSWER_S)
        run.wait(OFF_S)
    except subprocess.TimeoutExpired:
        print('guest: not shut down in %d s - not kept' % OFF_S, file=sys.stderr)
        return 1
    return 0


def ran(args, key, at):
    """The tree sent into the guest that answers at the port `at` and the command of `args` run in it, its logs brought
    back: the command's exit code, 1 where the guest took no tree."""
    carried = [name for name in BUILT if args.built and os.path.isdir(os.path.join(args.built, name))]
    if sent(key, at) or any(sent(key, at, os.path.join(args.built, name), BUILT[name], ()) for name in carried):
        print('guest: the tree, or what was built before, did not go in within %d s' % TREE_S, file=sys.stderr)
        return 1
    command = ['ssh', *SSH, '-i', key, '-p', str(at), '%s@%s' % (WHO, LOOPBACK),
               as_root('cd %s && %s' % (WORK, args.run or RUN))]
    with subprocess.Popen(command, stdin=subprocess.DEVNULL) as run:
        code = watched(run, key, at, args)
    brought(key, at, args.logs)
    for name in BUILT if args.built else ():            # whatever the run's end: what it built is the next one's
        brought(key, at, os.path.join(args.built, name), BUILT[name], ('.',))
    return code


def refused(args):
    """Why this machine does not run the guest of `args`, None where it does."""
    lacking = [name for name in (QEMU[0], *NEEDS) if shutil.which(name) is None]
    if lacking:
        return 'no %s on this machine - its manager lays: %s' % (', '.join(lacking), ' '.join(system.GUEST))
    if not virtualised():
        return 'no %s for %s on this %s machine: a guest is never emulated' % (KVM, MACHINE, platform.machine())
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('guest', choices=sorted(GUESTS))
    parser.add_argument('--run', help='a command run in the tree as root, in place of the new machine\'s run')
    parser.add_argument('--logs', default=os.path.join(REPO, '.cache', 'guest'), help='the console and the logs, kept there')
    parser.add_argument('--kept', help='where the image is unpacked: a folder with ROOM_GB free; a temporary one else')
    parser.add_argument('--within', type=int, default=RUN_S, help='how long the command may take, s: stopped past it')
    parser.add_argument('--cores', type=int, default=0, help="the guest's processors: the machine's where none is told")
    parser.add_argument('--built', help='a folder: what a run before built is taken from it, what this one built left in it')
    parser.add_argument('--says', help="the guest's file whose last line tells how far the command is: setup's, with no --run")
    parser.add_argument('--keep', help='a folder: a run that held leaves its machine there, shut down')
    parser.add_argument('--from', dest='kept_at', help='a folder --keep filled: that machine booted, ready')
    parser.add_argument('--needs', action='store_true', help="what a Linux runner's manager lays for a guest, said")
    args = parser.parse_args(argv)
    args.says = args.says if args.run else SAYS
    if args.needs:
        print(' '.join(system.GUEST))
        return 0
    why = refused(args)
    if why:
        print('guest: ' + why, file=sys.stderr)
        return 2
    os.makedirs(args.logs, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.kept) as kept:
        return tried(args, kept)


if __name__ == '__main__':
    sys.exit(main())
