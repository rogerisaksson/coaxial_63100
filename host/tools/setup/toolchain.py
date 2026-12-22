"""The firmware's compiler from Arm itself, per user, where a distribution packs none that links.

openSUSE's newlib-nano misses a function of its own and links nothing; a distribution not known here names none. Arm's
release of the major the ST bundle and CI build with is laid as a bundle is on Windows, so shell.py finds it there.
"""
import os
import platform
import sys
import tempfile

from tools.dev.shell import CROSS, LOCAL, ported
from tools.setup import said
from tools.setup.fetched import FAULTS, fetched, unpacked

#: The release, its file by this machine's processor, and each file's sha256 as Arm gives it.
RELEASE = '14.3.rel1'
FROM = 'https://developer.arm.com/-/media/Files/downloads/gnu/%s/binrel/%s.tar.xz'
NAMED = 'arm-gnu-toolchain-' + RELEASE + '-%s-arm-none-eabi'
DIGESTS = {'x86_64': '8f6903f8ceb084d9227b9ef991490413014d991874a1e34074443c2a72b14dbd',
           'aarch64': '2d465847eb1d05f876270494f51034de9ace9abe87a4222d079f3360240184d3'}
#: Where bundles of its kind are, and the need it stands for.
BUNDLES, NEED = os.path.join(LOCAL, 'stm32cube', 'bundles', 'gnu-tools-for-stm32'), CROSS
HOME = os.path.join(BUNDLES, RELEASE)


def makes():
    """Whether Arm makes one for this machine: a Linux of either processor."""
    return sys.platform == 'linux' and platform.machine() in DIGESTS


def on_path():
    """The compiler laid here put on this process' PATH, where there is one: Arm's own, or FreeBSD's port's."""
    for folder in (os.path.join(HOME, 'bin'), ported() or ''):
        if os.path.isdir(folder) and folder not in os.environ.get('PATH', '').split(os.pathsep):
            os.environ['PATH'] = folder + os.pathsep + os.environ.get('PATH', '')


def laid(report):
    """Arm's compiler fetched and laid: whether it is there."""
    name = NAMED % platform.machine()
    report.row(said.DOING, NEED, "Arm's own, " + RELEASE)
    try:
        os.makedirs(BUNDLES, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=BUNDLES) as scratch:
            unpacked(fetched(FROM % (RELEASE, name), DIGESTS[platform.machine()], scratch), scratch)
            os.replace(os.path.join(scratch, name), HOME)
    except FAULTS as e:
        print(e, file=sys.stderr)
        report.row(said.FAILED, NEED, "Arm's own: not laid - read the output above")
        report.left(FROM % (RELEASE, name))
        return False
    on_path()
    report.row(said.DONE, NEED, HOME)
    return True
