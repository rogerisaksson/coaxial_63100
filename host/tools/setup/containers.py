"""The gate in containers here: what drives the engine, its images, the other architecture.

The engine itself is each system's own to install (setup/linux.ps1, tools/setup/unix.py); once it answers, this is
alike: host/requirements-linux.txt, the runner's images of the engine's own architecture, and the other one's under
QEMU - on an x86 engine an Arm with SVE2 and SME2 (docs: --container sve2, sme2), on an Arm one GitHub's x86 runner.
"""
import os
import re
import shutil

from tools import HOST
from tools.dev import depends
from tools.dev.environment import LOCK
from tools.dev.machine_detector import CPUINFO
from tools.setup import engine_memory, ran, said
from tools.setup.packages import LAID

ENGINE = 'docker'
#: What drives the engine from Python.
DRIVES = 'requirements-linux.txt'
#: The QEMU registered where the engine's own lacks what is asked of it (binfmt): tonistiigi's image of one release -
#: 10.1 the first with SME2, 10.2.3 Docker Desktop's.
BINFMT = 'tonistiigi/binfmt:qemu-v10.2.3'
#: An engine's architecture by its own name, as images name it; the one the other is run under, QEMU's name for each.
ARCHS = {'x86_64': 'amd64', 'amd64': 'amd64', 'aarch64': 'arm64', 'arm64': 'arm64'}
OTHER, QEMU = {'amd64': 'arm64', 'arm64': 'amd64'}, {'amd64': 'qemu-x86_64', 'arm64': 'qemu-aarch64'}
#: What an emulated processor shows on its flags' line: the Arm the robot's cores are held on, any x86.
SHOWS = {'arm64': ('sve2', 'sme2'), 'amd64': ('sse2',)}
#: The images' tool, in host/.
RUNNER = os.path.join('tools', 'dev', 'linux.py')


def answers():
    """(version, architecture as images name it) of the engine that answers; None where none does."""
    if shutil.which(ENGINE) is None:
        return None
    code, words = ran.asked([ENGINE, 'info', '--format', '{{.ServerVersion}} {{.Architecture}}'])
    told = ran.last(words).split()
    return (told[0], ARCHS.get(told[1], told[1])) if code == 0 and len(told) == 2 else None


def drives(report):
    """The modules that drive the engine from Python: whether they are here, laid where they were not."""
    name, path = os.path.splitext(DRIVES)[0], os.path.join(HOST, DRIVES)
    lacks = ','.join(depends.absent(path))
    if not lacks:
        report.row(said.OK, name, 'all present')
        return True
    report.row(said.MISSING, name, lacks)
    by_hand = 'python -m pip install -r host/%s -c host/%s' % (DRIVES, LOCK)
    if report.check:
        report.left(by_hand)
        return False
    code = ran.shown(LAID, 'install', path)
    report.row(said.FAILED if code else said.DONE, name, 'pip exit %d' % code if code else 'installed')
    if code:
        report.left(by_hand + ' failed - read the output above')
    return code == 0


def flags(arch, pull):
    """The flags a container of `arch` shows on /proc/cpuinfo, '' where none runs; `pull` whether its image may be
    fetched for it ('never', 'missing')."""
    code, words = ran.asked([ENGINE, 'run', '--rm', '--pull', pull, '--platform', 'linux/' + arch, 'ubuntu:latest',
                             'grep', '-m1', '-iE', '^(features|flags)', CPUINFO])
    return words if code == 0 else ''


def _lacking(arch, pull):
    """What an emulated `arch` does not show of SHOWS; None where no container of it runs."""
    shown = flags(arch, pull)
    return [f for f in SHOWS[arch] if not re.search(r'\b%s\b' % f, shown)] if shown else None


def emulated(report, arch):
    """`arch` run on the engine by QEMU, registered anew where it shows too little: whether it runs."""
    name, register = arch + ' emulation', '%s run --privileged --rm %s --install %s' % (ENGINE, BINFMT, arch)
    lacks = _lacking(arch, 'never' if report.check else 'missing')
    if lacks == []:
        report.row(said.OK, name, 'QEMU: ' + ', '.join(SHOWS[arch]).upper())
        return True
    report.row(said.MISSING, name, 'no %s container ran' % arch if lacks is None else
               'its QEMU emulates no ' + ', '.join(lacks).upper())
    if report.check:
        report.left(register)
        return False
    for way in (('--uninstall', QEMU[arch]), ('--install', arch)):
        ran.asked([ENGINE, 'run', '--privileged', '--rm', BINFMT, *way])
    lacks = _lacking(arch, 'missing')
    report.row(said.FAILED if lacks != [] else said.DONE, name,
               'QEMU registered (%s)' % BINFMT if lacks == [] else 'still no container with ' + ', '.join(SHOWS[arch]))
    if lacks != []:
        report.left(register + '   (then setup again)')
    return lacks == []


def images(report, arch, own):
    """The runner's images of `arch` on the engine, built where they are not; emulated ones take minutes each."""
    name = 'runner images' if own else arch + ' runner images'
    by_hand = 'python tools/dev/linux.py --build --arch %s' % arch
    code, kept = ran.host(RUNNER, '--kept', '--arch', arch)
    if code == 0:
        report.row(said.OK, name, kept)
        return
    report.row(said.MISSING, name, kept)
    if report.check:
        report.left(by_hand + '   (in host/; run_tests.py --linux builds them too)')
        return
    code = ran.shown(RUNNER, '--build', '--arch', arch)
    report.row(said.FAILED if code else said.DONE, name, 'exit %d' % code if code else 'built')
    if code:
        report.left(by_hand + ' failed - run it in host/ and read the output')


def laid(report):
    """All of it on the engine that answers, each after what it needs."""
    report.head('container gate')
    told = answers()
    if told is None:
        report.row(said.MISSING, 'container engine', 'none answers')
        report.left('the container engine started: setup again once `%s info` answers' % ENGINE)
        return
    version, own = told
    report.row(said.OK, 'container engine', '%s %s, %s' % (ENGINE, version, own))
    if not drives(report):
        return
    engine_memory.laid(report, ENGINE)
    images(report, own, own=True)
    other = OTHER.get(own)
    if other and emulated(report, other):
        images(report, other, own=False)
