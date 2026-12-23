#!/usr/bin/env python3
"""A system the machine is not, a virtual machine on it: fetched, laid, booted, reached, setup tried.

    python3 host/tools/dev/guest.py freebsd --logs DIR             # on the machine's own virtualisation
    python3 host/tools/dev/guest.py freebsd --run 'uname -a'       # a command in it in place of the new machine's run
    python3 host/tools/dev/guest.py freebsd --built DIR            # the wheels and the library a run built, kept for the next
    python3 host/tools/dev/guest.py freebsd --keep DIR             # a run that held leaves the machine it laid there
    python3 host/tools/dev/guest.py freebsd --from DIR --run '...' # a kept machine booted, ready: no setup, the tree anew
    python3 host/tools/dev/guest.py windows --kept DIR             # Windows Server: its installer's machine kept in DIR
    python3 host/tools/dev/guest.py windows-arm64 --run ver --hold 3600   # Windows on Arm, emulated, left up to be asked
    sudo apt-get install -y $(python3 host/tools/dev/guest.py freebsd --needs)   # what a Linux runner lays for it first

A guest is a row of tools/dev/guest_rows.py: its system, its processor, its image held to a sha256, how it is seeded
and reached. An image its project made ready is the guest's disk as it comes, grown to the row's room and told by a
cloud-init disc who signs in (this run's key). An installer's image lays the machine first, unattended, by an answer
file on a seed disc (tools/dev/guest_windows.py); that machine is kept under --kept by all that defines it, laid anew
past an evaluation's days, and a run boots a leaf of it that is thrown away. What is fetched is kept there too
(IMAGES) and held to its sum each time it is used. A guest of the machine's own processor runs on the machine's
virtualisation, KVM, at about the machine's pace, and is refused where there is none: GitHub's arm64 runners show no
/dev/kvm (ubuntu-24.04-arm, asked there). A row that says so is emulated instead, on any machine and many times
slower (PACE): smoke and a trace alone. The tree goes in as it stands and the row's run is run in it
(tools/dev/guest_ways.py): what a person's machine has before the clone, then tools/dev/fresh.py from the install
page to the front page. Each wait ends, and says which it was. The guest's console, its screen where an installer
lays it, and the run's logs are kept in --logs. Standard library alone; QEMU, its disk tool, a seed's writer and ssh
are the machine's, by its own manager (--needs: tools/setup/system.py GUEST, EMULATED).

A machine that setup laid whole is kept (--keep: the guest shut down, its disk and its key in a folder) for the runs
that only need it ready - a workflow's cache holds the folder, keyed by all that defines it -, and booted from there
(--from): the tree sent anew over the one it holds, what setup laid beside it left standing.
"""
import argparse
import contextlib
import hashlib
import lzma
import os
import platform
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from typing import NamedTuple

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import REPO  # noqa: E402 - the standard library's alone: the runner has nothing of host/ laid
from tools.dev import guest_qemu, guest_ways, guest_windows  # noqa: E402
from tools.dev.guest_qemu import KVM, LOOPBACK  # noqa: E402
from tools.dev.guest_rows import CLOUD, DISC, GUESTS, SEEDED  # noqa: E402
from tools.dev.guest_ways import LOGS, SAID_IN, WAYS, Ways  # noqa: E402
from tools.setup import system  # noqa: E402
from tools.setup.fetched import fetched  # noqa: E402

#: What the machine is asked for beside QEMU itself: its disk tool, the seed's writer, ssh and its keys' maker.
NEEDS = ('qemu-img', 'genisoimage', 'ssh', 'ssh-keygen')
#: The seed's label, by which a guest's cloud-init knows it, and what it says.
LABEL, SEED = 'cidata', '#cloud-config\nssh_authorized_keys:\n  - %s\n'
TOLD = 'instance-id: guest\nlocal-hostname: guest\n'
#: How long a guest may take to answer ssh, and between two asks, s; a download's chunk. How long one ask of it, the
#: tree's way in or the logs' way back, and its command may take, s: each wait ends, and says which it was. How long
#: an installer may take to lay its machine, s, and how many times as long as each of these an emulated guest is
#: given - Windows on Arm on four emulated processors against Windows Server on four of the machine's.
UP_S, ASK_S, CHUNK = 600, 5, 1 << 20
ANSWER_S, TREE_S, RUN_S, LAY_S = 30, 900, 7200, 3600
PACE = {False: 1, True: 4}
#: ssh as a run asks it: no question, no host kept, a silent link kept alive.
SSH = ('-o', 'StrictHostKeyChecking=no', '-o', 'UserKnownHostsFile=/dev/null', '-o', 'LogLevel=ERROR',
       '-o', 'ServerAliveInterval=30', '-o', 'ConnectTimeout=10', '-o', 'BatchMode=yes')
#: What of the tree stays out of a guest: what is kept of other runs, and what this machine built.
WITHOUT = ('./.cache', './.venv', './build')
#: What a run tells of how far it is, in the guest: its last line is told here each BEAT_S, s, and a run whose line
#: stands still QUIET_S is stopped with that line - past the longest one build says nothing, scipy's 437 s as measured.
BEAT_S, QUIET_S = 60, 900
#: What is kept of a run: the guest's console, and its screen as it stood where its installer was not through.
CONSOLE, SCREEN = 'console.log', 'screen.png'
#: A kept machine's files in its folder, its disk and its key; how long a guest may take to shut down, s.
DISK, KEY, OFF_S = 'disk.qcow2', 'key', 300
#: Under --kept: what is fetched, and an installer's machine by its guest's name and the head of what defines it,
#: so many digits - under another name till all of it is there; the ending of an image its project packed; an
#: evaluation's day, s; a run's own folder there, after its guest's name.
IMAGES, BASE, DIGITS, HALF, PACKED, DAY_S, RUN = 'images', 'base-%s-%s', 12, '.half', '.xz', 86400, '.run.'


class Reach(NamedTuple):
    """A guest that is asked by ssh: its system's ways, who signs in, by which key, at which port of this machine,
    and how many times as long as a guest on the machine's own virtualisation each of its answers is waited for."""
    ways: Ways
    who: str
    key: str
    at: int
    pace: int


def held(url, digest, folder):
    """The path of the file at `url` in the folder `folder`, its bytes held to `digest` (sha256): taken where the
    file is there and its sum holds, fetched else."""
    os.makedirs(folder, exist_ok=True)
    path, read = os.path.join(folder, url.rsplit('/', 1)[1]), hashlib.sha256()
    if os.path.exists(path):
        with open(path, 'rb') as f:
            for chunk in iter(lambda: f.read(CHUNK), b''):
                read.update(chunk)
    return path if read.hexdigest() == digest else fetched(url, digest, folder)


def disk(row, kept, images):
    """The image of the guest `row` unpacked in the folder `kept` and grown, fetched into `images`: its path."""
    packed = held(row.image, row.sha256, images)
    path = os.path.join(kept, os.path.basename(packed)[:-len(PACKED)])
    with lzma.open(packed) as read, open(path, 'wb') as written:
        shutil.copyfileobj(read, written, CHUNK)
    subprocess.run(['qemu-img', 'resize', path, '%dG' % row.room_gb], check=True, stdout=subprocess.DEVNULL)
    return path


def keyed(kept):
    """A key of this run's own in the folder `kept`: (its path, its public line)."""
    path = os.path.join(kept, KEY)
    subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', path], check=True)
    with open(path + '.pub', encoding='ascii') as f:
        return path, f.read().strip()


def port():
    """A port of this machine nothing listens on."""
    with socket.socket() as probe:
        probe.bind((LOOPBACK, 0))
        return probe.getsockname()[1]


def asked(reach, command, **how):
    """`command` run in the guest `reach` by ssh: the process ended, its code not judged; `how` gives its bound
    (timeout, s), past which subprocess.TimeoutExpired is the caller's to tell."""
    return subprocess.run(['ssh', *SSH, '-i', reach.key, '-p', str(reach.at), '%s@%s' % (reach.who, LOOPBACK), command],
                          check=False, **how)


def answers(run, reach, seconds, each=lambda: None):
    """Whether the guest `run` takes a command by ssh within `seconds`: asked till it does or its QEMU ends, `each`
    called between two asks."""
    until = time.monotonic() + seconds
    while time.monotonic() < until and run.poll() is None:
        try:
            if asked(reach, reach.ways.there, stdin=subprocess.DEVNULL, capture_output=True,
                     timeout=ANSWER_S * reach.pace).returncode == 0:
                return True
        except subprocess.TimeoutExpired:
            pass                                        # a guest half up takes the link and says nothing yet
        each()
        time.sleep(ASK_S)
    return False


def sent(reach, folder, to, names=('.',), without=()):
    """`names` of the folder `folder` unpacked in the guest at `to`, what is named `without` left out, each file the
    guest's root's own there, as git asks of a tree it reads: tar's code there."""
    with subprocess.Popen(['tar', '-C', folder, *('--exclude=' + name for name in without), '-cf', '-', *names],
                          stdout=subprocess.PIPE) as packing:
        try:
            code = asked(reach, reach.ways.run(reach.ways.unpacks.format(to=to)), stdin=packing.stdout,
                         timeout=TREE_S * reach.pace).returncode
        except subprocess.TimeoutExpired:
            packing.kill()
            code = 1
    return packing.returncode or code


def brought(reach, into, under, names):
    """What there is of `names` under the guest's folder `under` brought back into the folder `into`."""
    os.makedirs(into, exist_ok=True)
    with subprocess.Popen(['tar', '-xf', '-', '-C', into], stdin=subprocess.PIPE, stderr=subprocess.DEVNULL) as unpacking:
        try:                                            # as it comes: what a run built is gigabytes
            asked(reach, reach.ways.run(reach.ways.packs.format(under=under, names=' '.join(names))),
                  timeout=TREE_S * reach.pace, stdin=subprocess.DEVNULL, stdout=unpacking.stdin, stderr=subprocess.DEVNULL)
        except subprocess.TimeoutExpired:
            print('guest: %s did not come back in %d s' % (under, TREE_S * reach.pace), file=sys.stderr)
        if unpacking.stdin is not None:
            unpacking.stdin.close()


def heard(reach, says):
    """The last line of the guest's file `says`, '' where there is none yet or the guest does not answer."""
    try:
        told = asked(reach, reach.ways.run(reach.ways.tails.format(path=says)), stdin=subprocess.DEVNULL,
                     capture_output=True, timeout=ANSWER_S * reach.pace).stdout
    except subprocess.TimeoutExpired:
        return ''
    return told.decode('utf-8', 'replace').strip()


def watched(run, reach, says, within):
    """The exit code of the guest's command `run`, what it says (the guest's file `says`, where it names one) told
    each BEAT_S as it changes; 1 where it is stopped: its line stood still QUIET_S, or it ran past `within`, s - said
    with the line it stopped at."""
    began = moved = time.monotonic()
    last = ''
    while True:
        try:
            return run.wait(BEAT_S)
        except subprocess.TimeoutExpired:
            line, now = heard(reach, says) if says else '', time.monotonic()
        if line != last:
            last, moved = line, now
            print('%s guest: %s' % (time.strftime('%H:%M:%S'), line), flush=True)
        still, long = bool(says) and now - moved > QUIET_S * reach.pace, now - began > within
        if still or long:
            run.kill()
            print('guest: stopped, %s - its last line: %s' % (
                'nothing said for %d s' % (QUIET_S * reach.pace) if still else 'not ended in %d s' % within, last),
                file=sys.stderr)
            return 1


@contextlib.contextmanager
def up(args, row, image, discs=()):
    """The guest `row` of `args` booted on the disk `image` and the discs `discs` while the block runs, ended after
    it: (its QEMU, the port of this machine its ssh is at)."""
    at = port()
    words = guest_qemu.words(row, image, at, os.path.join(args.logs, CONSOLE), args.cores, discs)
    with subprocess.Popen(words, stdin=subprocess.DEVNULL) as run:
        try:
            yield run, at
        finally:
            run.terminate()


def unanswered(args, row, image, seconds):
    """1, said: the guest of `args` on the disk `image` never took a command in `seconds` - where its console is,
    and its screen as it stands where an installer lays it."""
    shown = os.path.join(args.logs, SCREEN)
    seen = row.seeded != CLOUD and guest_qemu.shot(image, shown)
    print('guest: %s never answered ssh in %d s - its console is %s%s' % (
        args.guest, seconds, os.path.join(args.logs, CONSOLE), ', its screen %s' % shown if seen else ''), file=sys.stderr)
    return 1


def lay(args, row, kept, images):
    """The machine of the guest `row` of `args` laid in the folder `kept` by its own installer, unattended, what it
    reads fetched into `images`: its disk and its key there, shut down whole - 0, or 1 where the installer was not
    through within LAY_S or the machine did not shut down."""
    key, public = keyed(kept)
    image = os.path.join(kept, DISK)
    subprocess.run(['qemu-img', 'create', '-q', '-f', 'qcow2', image, '%dG' % row.room_gb], check=True)
    guest_qemu.settled(row, image)
    beside = {one: held(one.url, one.sha256, images) for one in row.beside if one.kind in (DISC, SEEDED)}
    seeded = guest_windows.seed(kept, args.guest, row, public, [path for one, path in beside.items() if one.kind == SEEDED])
    discs = (held(row.image, row.sha256, images), *(path for one, path in beside.items() if one.kind == DISC), seeded)
    pace = PACE[row.emulated]
    if guest_qemu.trapped(row, kept) is False:
        print(guest_windows.STILLS, flush=True)
    with up(args, row, image, discs) as (run, at):
        guest_qemu.pressed(row, image, UP_S * pace)
        reach = Reach(WAYS[row.system], row.who, key, at, pace)
        if not answers(run, reach, LAY_S * pace, lambda: guest_qemu.shot(image, os.path.join(args.logs, SCREEN))):
            return unanswered(args, row, image, LAY_S * pace)
        return stopped(run, reach)


def based(args, row, kept, images):
    """The folder of the machine of the guest `row` of `args` as its installer laid it, kept beside `images` under
    what defines it; laid now, in `kept`, where none is kept or an evaluation's days are out. None where it was not."""
    base = os.path.join(os.path.dirname(images), BASE % (args.guest, guest_windows.defined(args.guest, row)[:DIGITS]))
    if os.path.isdir(base) and row.days and time.time() - os.path.getmtime(base) > row.days * DAY_S:
        print('guest: the machine kept at %s is past its %d days - laid anew' % (base, row.days), flush=True)
        shutil.rmtree(base)
    if not os.path.isdir(base):
        began = time.monotonic()
        if lay(args, row, kept, images):
            return None
        shutil.rmtree(base + HALF, ignore_errors=True)
        os.makedirs(base + HALF)
        for name in (DISK, KEY, KEY + '.pub', guest_qemu.SETTINGS):
            if os.path.exists(os.path.join(kept, name)):
                shutil.move(os.path.join(kept, name), os.path.join(base + HALF, name))
        os.replace(base + HALF, base)
        print('guest: %s laid by its installer in %d s, kept at %s' % (args.guest, time.monotonic() - began, base), flush=True)
    return base


def machine(args, row, kept):
    """(key, disk, discs) of the guest `row` of `args`: a kept machine's own, no seed to tell it again; a new one's
    in the folder `kept`, its project's image and a key of this run; or a leaf, in `kept`, of the machine its
    installer laid. None where an installer did not lay one."""
    if args.kept_at:
        return os.path.join(args.kept_at, KEY), os.path.join(args.kept_at, DISK), ()
    images = os.path.join(args.kept or kept, IMAGES)
    if row.seeded == CLOUD:
        key, public = keyed(kept)
        return key, disk(row, kept, images), (guest_qemu.disc(kept, LABEL, {'user-data': SEED % public, 'meta-data': TOLD}),)
    base = based(args, row, kept, images)
    if base is None:
        return None
    image = os.path.join(kept, DISK)
    subprocess.run(['qemu-img', 'create', '-q', '-f', 'qcow2', '-F', 'qcow2', '-b', os.path.join(base, DISK), image], check=True)
    guest_qemu.settled(row, image, os.path.join(base, guest_qemu.SETTINGS))
    return os.path.join(base, KEY), image, ()


def stopped(run, reach):
    """The guest `run` shut down as its system does it, its disk whole: 0, or 1 where it did not end in OFF_S."""
    try:
        asked(reach, reach.ways.run(reach.ways.stops), stdin=subprocess.DEVNULL, timeout=ANSWER_S * reach.pace)
        run.wait(OFF_S * reach.pace)
    except subprocess.TimeoutExpired:
        print('guest: not shut down in %d s - not kept' % (OFF_S * reach.pace), file=sys.stderr)
        return 1
    return 0


def taken(args, row, reach, images):
    """Whether the guest `reach` took the tree, what was built before, and what its row lays before the run, fetched
    into `images`."""
    ways = reach.ways
    carried = [name for name in ways.built if args.built and os.path.isdir(os.path.join(args.built, name))]
    files = [] if args.run else [held(url, digest, images) for url, digest in guest_ways.laid(args.guest, row)]
    return not (sent(reach, REPO, ways.work, without=WITHOUT)
                or any(sent(reach, os.path.join(args.built, name), ways.built[name]) for name in carried)
                or (files and sent(reach, images, guest_ways.PUT, [os.path.basename(path) for path in files])))


def stepped(args, row, reach):
    """The exit code of the run of `args` in the tree of the guest `reach`: its command, or the row's steps in turn
    while they hold, the one that did not said."""
    ways, code = reach.ways, 0
    for command, says in [(args.run, args.says)] if args.run else guest_ways.steps(args.guest, row, args):
        asks = ['ssh', *SSH, '-i', reach.key, '-p', str(reach.at), '%s@%s' % (reach.who, LOOPBACK),
                ways.run(ways.enters.format(to=ways.work, command=command))]
        with subprocess.Popen(asks, stdin=subprocess.DEVNULL) as run:
            code = watched(run, reach, says, args.within)
        if code:
            print('guest: left with %d: %s' % (code, command), file=sys.stderr)
            break
    return code


def ran(args, row, reach, images):
    """The tree sent into the guest `reach` with what goes in beside it and the run of `args` made in it, its logs
    brought back: the run's exit code, 1 where the guest did not take what it was sent."""
    ways = reach.ways
    if not taken(args, row, reach, images):
        print('guest: the tree, or what goes in beside it, did not go in within %d s' % (TREE_S * reach.pace), file=sys.stderr)
        return 1
    code = stepped(args, row, reach)
    brought(reach, args.logs, ways.work, (LOGS, SAID_IN))
    for name in ways.built if args.built else ():       # whatever the run's end: what it built is the next one's
        brought(reach, os.path.join(args.built, name), ways.built[name], ('.',))
    return code


def tried(args, kept):
    """The guest of `args` booted on what the folder `kept` holds and its run made in it: the run's exit code, 1
    where the guest was not laid, never answered or took no tree."""
    row = GUESTS[args.guest]
    found = machine(args, row, kept)
    if found is None:
        return 1
    (key, image, discs), pace = found, PACE[row.emulated]
    with up(args, row, image, discs) as (run, at):
        reach = Reach(WAYS[row.system], row.who, key, at, pace)
        if not answers(run, reach, UP_S * pace):
            return unanswered(args, row, image, UP_S * pace)
        code = ran(args, row, reach, os.path.join(args.kept or kept, IMAGES))
        if args.hold:
            print('guest: up for %d s more: ssh -i %s -p %d %s@%s' % (args.hold, key, at, row.who, LOOPBACK), flush=True)
            with contextlib.suppress(subprocess.TimeoutExpired):
                run.wait(args.hold)
        if code == 0 and args.keep:
            code = stopped(run, reach)
    if code == 0 and args.keep:
        os.makedirs(args.keep, exist_ok=True)
        for path, name in ((image, DISK), (key, KEY), (key + '.pub', KEY + '.pub')):
            shutil.move(path, os.path.join(args.keep, name))
    return code


def needs(row):
    """What a Linux machine's manager lays for the guest `row`."""
    return system.EMULATED if row.emulated else system.GUEST + system.UEFI * row.uefi


def refused(args):
    """Why this machine does not run the guest of `args`, None where it does."""
    row = GUESTS[args.guest]
    lacking = [name for name in (guest_qemu.MACHINES[row.machine][0], *NEEDS) if shutil.which(name) is None]
    if lacking:
        return 'no %s on this machine - its manager lays: %s' % (', '.join(lacking), ' '.join(needs(row)))
    if not row.emulated and not guest_qemu.virtualised(row):
        return 'no %s for %s on this %s machine: this guest is never emulated' % (KVM, row.machine, platform.machine())
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('guest', choices=sorted(GUESTS))
    parser.add_argument('--run', help='a command run in the tree as root, in place of the new machine\'s run')
    parser.add_argument('--logs', default=os.path.join(REPO, '.cache', 'guest'), help='the console and the logs, kept there')
    parser.add_argument('--kept', help='where images are fetched and unpacked and an installer\'s machine is kept: a '
                        'folder with the row\'s room free; a temporary one else')
    parser.add_argument('--within', type=int, default=RUN_S, help='how long a command may take, s: stopped past it')
    parser.add_argument('--cores', type=int, default=0, help="the guest's processors: the machine's where none is told")
    parser.add_argument('--built', help='a folder: what a run before built is taken from it, what this one built left in it')
    parser.add_argument('--says', help="the guest's file whose last line tells how far --run's command is")
    parser.add_argument('--suites', help="the relay's words of the part a Windows guest runs after setup, in place of its rows' turn")
    parser.add_argument('--seed', type=int, default=1, help="the gate run's seed that part is the turn of")
    parser.add_argument('--hold', type=int, default=0, help='how long the guest is left up after its run, s, to be asked by its key')
    parser.add_argument('--keep', help='a folder: a run that held leaves its machine there, shut down')
    parser.add_argument('--from', dest='kept_at', help='a folder --keep filled: that machine booted, ready')
    parser.add_argument('--needs', action='store_true', help="what a Linux runner's manager lays for a guest, said")
    args = parser.parse_args(argv)
    args.links = os.environ.get(guest_ways.LINKS, '')
    if args.needs:
        print(' '.join(needs(GUESTS[args.guest])))
        return 0
    why = refused(args)
    if why:
        print('guest: ' + why, file=sys.stderr)
        return 2
    os.makedirs(args.logs, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.kept, prefix=args.guest + RUN) as kept:
        return tried(args, kept)


if __name__ == '__main__':
    sys.exit(main())
